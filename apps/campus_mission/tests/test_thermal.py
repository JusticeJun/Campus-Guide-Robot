import asyncio

import pytest

from campus_mission.local_ai import _chat_attempt
from campus_mission.thermal import ThermalGuard, ThermalLimit
from campus_mission.runtime import Runtime
from test_runtime import Bridge, Manager, Supervisor


def zone(root, number, name, temperature):
    path = root / f'thermal_zone{number}'
    path.mkdir()
    (path/'type').write_text(name)
    (path/'temp').write_text(temperature)


def test_uses_hottest_valid_soc_sensor_and_ignores_powered_down_zones(tmp_path):
    zone(tmp_path, 0, 'cpu-thermal', '54000')
    zone(tmp_path, 1, 'gpu-thermal', '-256000')
    zone(tmp_path, 2, 'cv0-thermal', 'unavailable')
    zone(tmp_path, 3, 'soc1-thermal', '78000')
    guard = ThermalGuard(tmp_path, enabled=True)
    assert guard.sample() == 78
    assert guard.snapshot()['temperature_c'] == 78


def test_missing_cpu_temperature_refuses_work(tmp_path):
    zone(tmp_path, 0, 'gpu-thermal', '50000')
    with pytest.raises(ThermalLimit, match='온도'):
        asyncio.run(ThermalGuard(tmp_path, enabled=True).wait_ready())


def test_only_a_new_power_event_during_inference_stops_work(tmp_path):
    thermal = tmp_path/'thermal'
    thermal.mkdir()
    zone(thermal,0,'cpu-thermal','64000')
    hw = tmp_path/'hwmon'/'hwmon8'
    hw.mkdir(parents=True)
    (hw/'name').write_text('soctherm_oc')
    counter = hw/'oc3_event_cnt'
    counter.write_text('74')
    async def run():
        guard = ThermalGuard(thermal,enabled=True)
        guard.poll_seconds = .002
        assert await guard.run_inference(asyncio.sleep(.006,result='ok')) == 'ok'
        before = guard.read_power_counters()
        counter.write_text('75')
        with pytest.raises(ThermalLimit,match='전력 보호'):
            await guard.watch(before)
        assert guard.snapshot()['phase']=='power_limited'
    asyncio.run(run())


def test_cooling_has_hysteresis_and_reports_progress(monkeypatch):
    guard = ThermalGuard(enabled=True)
    values = iter([75, 74, 70, 65])
    monkeypatch.setattr(guard, 'sample', lambda: next(values))
    guard.poll_seconds = .001
    messages = []
    asyncio.run(guard.wait_ready(messages.append))
    assert len(messages) == 3 and '65°C' in messages[0]
    assert guard.snapshot()['phase'] == 'ready'


def test_cooling_timeout_does_not_allow_work(monkeypatch):
    guard = ThermalGuard(enabled=True)
    guard.wait_seconds = 0
    monkeypatch.setattr(guard, 'sample', lambda: 80)
    with pytest.raises(ThermalLimit, match='충분히 식지'):
        asyncio.run(guard.wait_ready())


def test_cooling_wait_is_cancelable(monkeypatch):
    async def scenario():
        guard = ThermalGuard(enabled=True)
        monkeypatch.setattr(guard, 'sample', lambda: 80)
        task = asyncio.create_task(guard.wait_ready())
        await asyncio.sleep(0)
        task.cancel()
        with pytest.raises(asyncio.CancelledError):
            await task
    asyncio.run(scenario())


@pytest.mark.parametrize('failure', ['overheated', 'sensor_lost'])
def test_inference_stops_ai_and_awaits_request_before_empty_restart(monkeypatch,failure):
    async def scenario():
        guard = ThermalGuard(enabled=True)
        events = []
        stopped = asyncio.Event()
        async def request():
            await stopped.wait()
            events.append('request_exited')
            raise RuntimeError('connection closed')
        def sample():
            if failure == 'sensor_lost':raise ThermalLimit('sensor unavailable')
            return 85
        async def service(action):
            assert action == 'stop'
            events.append('stop_ai')
            stopped.set()
        async def restart():
            assert 'request_exited' in events
            events.append('start_empty_ai')
        monkeypatch.setattr(guard, 'sample', sample)
        monkeypatch.setattr(guard, 'service', service)
        monkeypatch.setattr(guard, 'restart_empty_server', restart)
        with pytest.raises(ThermalLimit):
            await guard.run_inference(request())
        assert events == ['stop_ai', 'request_exited', 'start_empty_ai']
    asyncio.run(scenario())


def test_normal_inference_never_restarts_ai(monkeypatch):
    async def scenario():
        guard = ThermalGuard(enabled=True)
        monkeypatch.setattr(guard, 'sample', lambda: 55)
        async def service(*args):pytest.fail('cool inference must not restart AI')
        monkeypatch.setattr(guard, 'service', service)
        async def request():
            await asyncio.sleep(.001)
            return {'done':True}
        assert await guard.run_inference(request()) == {'done':True}
        assert guard.snapshot()['peak_c'] == 55
    asyncio.run(scenario())


def test_cancellation_keeps_interlock_during_thermal_shutdown(monkeypatch):
    async def scenario():
        guard = ThermalGuard(enabled=True)
        entered = asyncio.Event()
        finish = asyncio.Event()
        events = []
        async def run(operation):
            operation.close()  # This test replaces the blocking HTTP worker.
            entered.set()
            await finish.wait()
            events.append('thermal_shutdown_finished')
            raise ThermalLimit('stopped for temperature')
        async def evict():events.append('evict')
        monkeypatch.setattr(guard, 'run_inference', run)
        monkeypatch.setattr('campus_mission.local_ai.evict_models', evict)
        task = asyncio.create_task(_chat_attempt({}, guard))
        await entered.wait()
        task.cancel()
        await asyncio.sleep(0)
        assert not task.done()
        finish.set()
        with pytest.raises(asyncio.CancelledError):await task
        assert events == ['thermal_shutdown_finished','evict']
    asyncio.run(scenario())


def test_navigation_thermal_failure_does_not_start_sensors_or_arm():
    async def scenario():
        bridge, supervisor = Bridge(), Supervisor()
        runtime = Runtime(bridge, Manager(), supervisor)
        class Hot:
            async def wait_ready(self, notify):raise ThermalLimit('cooling required')
        runtime.thermal = Hot()
        await runtime.prepare()
        await runtime.task
        assert runtime.state['phase'] == 'failed'
        assert supervisor.started == 0
        assert 'prepare_vehicle' not in bridge.calls and 'runtime' not in bridge.calls
    asyncio.run(scenario())
