"""Conservative workload admission on Jetson; native fan/DVFS remain enabled."""
import asyncio
from pathlib import Path
import time


class ThermalLimit(RuntimeError):
    """Cooling or temperature telemetry requires stopping model work."""


class ThermalGuard:
    # Application margins, not NVIDIA hardware damage/shutdown limits.
    start_c = 75.0
    resume_c = 65.0
    stop_c = 85.0
    poll_seconds = 1.0
    wait_seconds = 120.0

    def __init__(self, root='/sys/class/thermal', enabled=None):
        self.root = Path(root)
        if enabled is None:
            try:
                enabled = b'tegra234' in Path('/proc/device-tree/compatible').read_bytes()
            except OSError:
                enabled = False
        self.enabled = enabled
        self.state = {'enabled': enabled, 'phase': 'idle', 'temperature_c': None}
        self.power_counters = []
        if enabled:
            for name in (self.root.parent/'hwmon').glob('hwmon*/name'):
                try:
                    if name.read_text().strip() == 'soctherm_oc':
                        self.power_counters = sorted(name.parent.glob('oc*_event_cnt'))
                        break
                except OSError:
                    continue

    def read_power_counters(self):
        try:
            values = {p.name:int(p.read_text()) for p in self.power_counters}
        except (OSError, ValueError, TypeError):
            raise ThermalLimit('보드 전력 보호 센서를 읽을 수 없어 AI 실행을 중지했습니다.') from None
        if values:
            self.state['power_events'] = values
        return values

    def snapshot(self):
        return dict(self.state)

    def sample(self):
        temperatures = {}
        for zone in self.root.glob('thermal_zone*'):
            try:
                name = (zone/'type').read_text().strip()
                # CV zones can be powered down and return invalid reads.
                if name not in ('cpu-thermal', 'gpu-thermal', 'soc0-thermal',
                                'soc1-thermal', 'soc2-thermal', 'tj-thermal'):
                    continue
                value = int((zone/'temp').read_text()) / 1000
                if 0 <= value <= 125:
                    temperatures[name] = value
            except (OSError, ValueError, TypeError):
                continue
        # CPU telemetry must remain readable even while GPU is powered down.
        if 'cpu-thermal' not in temperatures:
            self.state.update(phase='unavailable', temperature_c=None)
            raise ThermalLimit('보드 온도를 확인할 수 없어 작업을 진행할 수 없습니다. 온도 센서를 확인하세요.')
        peak = max(temperatures.values())
        self.state.update(temperature_c=round(peak, 1), sensors=temperatures,
                          sampled_at=time.time())
        return peak

    async def wait_ready(self, notify=None):
        if not self.enabled:
            return
        temperature = self.sample()
        if temperature < self.start_c:
            self.state['phase'] = 'ready'
            return
        deadline = time.monotonic() + self.wait_seconds
        self.state['phase'] = 'cooling'
        while temperature > self.resume_c:
            if notify:
                notify(f'보드 온도 {temperature:.1f}°C · {self.resume_c:.0f}°C 이하로 식기를 기다립니다.')
            if time.monotonic() >= deadline:
                raise ThermalLimit('보드가 충분히 식지 않아 실행하지 않았습니다. 팬·통풍 상태를 확인한 뒤 다시 요청하세요.')
            await asyncio.sleep(self.poll_seconds)
            temperature = self.sample()
        self.state['phase'] = 'ready'

    async def watch(self, initial_power=None):
        peak = 0.0
        while True:
            temperature = self.sample()
            peak = max(peak, temperature)
            self.state.update(phase='inference', peak_c=round(peak, 1))
            if initial_power:
                counts = self.read_power_counters()
                if any(counts[name] > count for name,count in initial_power.items()):
                    self.state['phase'] = 'power_limited'
                    raise ThermalLimit('AI 실행 중 보드 전력 보호가 작동해 추론을 중지했습니다. 전원 상태를 확인한 뒤 다시 요청하세요.')
            if temperature >= self.stop_c:
                self.state['phase'] = 'overheated'
                raise ThermalLimit(f'보드 온도가 {temperature:.1f}°C에 도달해 AI 실행을 중지했습니다. 식은 뒤 다시 요청하세요.')
            await asyncio.sleep(self.poll_seconds)

    async def service(self, action):
        # This dedicated unit owns all Ollama runners; never stop navigation
        # or unrelated user processes to cool an inference request.
        process = await asyncio.create_subprocess_exec(
            'systemctl', '--user', action, 'campus-ai.service',
            stdout=asyncio.subprocess.DEVNULL, stderr=asyncio.subprocess.PIPE)
        try:
            _, _ = await asyncio.wait_for(process.communicate(), 45)
        except asyncio.TimeoutError:
            process.kill()
            await process.wait()
            raise ThermalLimit('AI 서비스의 온도 보호 처리를 확인하지 못했습니다.') from None
        if process.returncode:
            raise ThermalLimit('AI 서비스의 온도 보호 처리를 완료하지 못했습니다.')

    async def restart_empty_server(self):
        from .local_ai import rpc
        await self.service('start')
        for _ in range(30):
            try:
                result = await asyncio.to_thread(rpc, '/api/ps', None, 2)
                if not result.get('models'):
                    return
            except RuntimeError:
                pass
            await asyncio.sleep(.2)
        raise ThermalLimit('온도 보호 후 AI 모델 메모리 해제를 확인하지 못했습니다.')

    async def run_inference(self, operation):
        if not self.enabled:
            return await operation
        try:
            initial_power = self.read_power_counters()
        except ThermalLimit:
            operation.close()
            raise
        request = asyncio.create_task(operation)
        monitor = asyncio.create_task(self.watch(initial_power))
        try:
            done, _ = await asyncio.wait((request, monitor), return_when=asyncio.FIRST_COMPLETED)
            if monitor in done:
                error = monitor.exception()
                # Stop the whole AI cgroup before releasing the resource lock.
                # The HTTP request exits when its runner is terminated.
                await self.service('stop')
                await asyncio.gather(request, return_exceptions=True)
                await self.restart_empty_server()
                raise error
            return await request
        finally:
            monitor.cancel()
            await asyncio.gather(monitor, return_exceptions=True)
            # The caller shields this entire operation, including shutdown,
            # so cancellation cannot hand model memory to navigation early.
            await asyncio.gather(request, return_exceptions=True)
            if self.state['phase'] == 'inference':
                self.state['phase'] = 'ready'
            from .evaluation import active_recorder
            recorder = active_recorder.get()
            if recorder:
                recorder.record('thermal_inference', **self.snapshot())
