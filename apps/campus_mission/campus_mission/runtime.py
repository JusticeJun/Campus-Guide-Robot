"""Operator-triggered startup; boot and web reconnect never arm the rover."""
import asyncio
import json
import os
from pathlib import Path
import time
import uuid
from .vehicle_authority import OVERRIDE
from .location_readiness import location_ready, position_known
from .ros_worker import camera_restart_allowed


class NavigationStartupFailure(RuntimeError):
    """A supervised launch ended before preparation could complete."""


class SystemdNavigation:
    unit = 'campus-navigation.service'

    async def command(self, *args):
        process = await asyncio.create_subprocess_exec(
            'systemctl', '--user', *args, self.unit,
            stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.PIPE)
        try:
            out, err = await asyncio.wait_for(process.communicate(), 12)
        except asyncio.TimeoutError:
            process.kill()
            await process.wait()
            raise RuntimeError('서비스 관리자 응답이 지연됩니다.') from None
        return process.returncode, out.decode().strip(), err.decode().strip()

    async def status(self):
        _, out, _ = await self.command('is-active')
        return out

    async def health(self):
        properties = ('ActiveState', 'SubState', 'Result', 'ExecMainCode',
                      'ExecMainStatus', 'ExecMainPID', 'ExecMainStartTimestampMonotonic',
                      'InvocationID')
        code, out, error = await self.command(
            'show', *('--property='+key for key in properties))
        if code:
            raise RuntimeError('주행 서비스 상태 확인 실패: '+error[:300])
        result = dict(line.split('=', 1) for line in out.splitlines() if '=' in line)
        # An old successful/failed session must never describe a new launch.
        invocation = result.get('InvocationID')
        path = Path(os.environ.get('CAMPUS_NAV_PROCESS_STATUS_FILE',
                                   str(Path.home()/'.local/state/campus-rover/navigation-process.json')))
        try:
            data = path.read_bytes()
            process = json.loads(data) if len(data) <= 65536 else None
        except (OSError, ValueError):
            process = None
        matched = (invocation and isinstance(process, dict)
                   and process.get('invocation_id') == invocation)
        if (not invocation and isinstance(process, dict) and process.get('invocation_id')
                and result.get('ActiveState') in ('inactive', 'failed')):
            # systemd may clear InvocationID once inactive. ExecMainPID and its
            # monotonic start time still identify the most recent execution.
            try:
                main_pid = int(result['ExecMainPID'])
                delta = int(process['start_monotonic_ns']) - int(result['ExecMainStartTimestampMonotonic'])*1000
                matched = (main_pid > 0 and main_pid == int(process['pid'])
                           and process['boot_id'] == Path('/proc/sys/kernel/random/boot_id').read_text().strip()
                           and 0 <= delta <= 30_000_000_000)
            except (KeyError, ValueError, TypeError, OSError):
                matched = False
        if matched:
            # Required launch helpers fail before ROS finishes shutting down.
            # Read the current session's cause now, while the wrapper still
            # reports 'running', rather than mislabel its later FCU disconnect.
            try:
                failure_path = Path(process['session'])/'startup_failure.json'
                raw = failure_path.read_bytes()
                failure = json.loads(raw) if len(raw) <= 65536 else {}
                if (failure.get('status') == 'failed'
                        and process['start_time_ns'] <= failure.get('time_ns', 0) <= time.time_ns()+1_000_000_000):
                    process = {**process, 'state': 'failed',
                               'reason': str(failure.get('reason') or 'Navigation initialization failed'),
                               'startup_failure': failure}
            except (OSError, ValueError, KeyError, TypeError):
                pass
            result['process'] = process
        return result

    async def start(self):
        code, _, error = await self.command('start', '--no-block')
        if code:
            raise RuntimeError('주행 서비스 시작 실패: '+error[:300])

    async def stop(self):
        code, _, error = await self.command('stop', '--no-block')
        if code:
            raise RuntimeError('주행 서비스 종료 실패: '+error[:300])


class Runtime:
    def __init__(self, bridge, manager, supervisor=None, wait_seconds=900):
        self.bridge, self.manager = bridge, manager
        self.supervisor = supervisor or SystemdNavigation()
        self.wait_seconds = wait_seconds
        self.task = None
        self.cancel_task = None
        self.request_id = None
        self.control_revision = 0
        self.started_at = None
        self.started_monotonic = None
        self.thermal = None
        self.arm_requested = False
        self.navigation_supervised = False
        self.navigation_started_at = None
        self.navigation_requested_ns = None
        self.navigation_seen_running = False
        self.navigation_invocation_id = None
        self.state = {'phase': 'idle', 'message': '주행을 허가하면 현재 위치를 확인하고 출발 준비를 마칩니다.'}

    def update(self, phase, message):
        changed = self.state.get('phase') != phase or self.state.get('message') != message
        self.state = {**self.state, 'phase': phase, 'message': message,
                      'updated_at': time.time(), 'started_at': self.started_at}
        recorder = getattr(self.manager, 'evaluation', None)
        if changed and recorder:
            recorder.record('vehicle_preparation', request_id=self.request_id, phase=phase,
                            message=message, control_revision=self.control_revision,
                            control_event=self.bridge.state.get('control_event'),
                            fcu=self.bridge.state.get('fcu'))

    def snapshot(self):
        elapsed = time.monotonic()-self.started_monotonic if self.started_monotonic else 0
        message = self.state['message']
        phase = self.state.get('phase')
        if phase in ('starting', 'localizing'):
            message = startup_message(self.bridge.state, self.arm_requested)
        elif phase == 'recovering':
            message = self.state['message']
        elif phase in ('failed', 'cancel_failed'):
            message = preparation_failure(message)
        if self.state.get('phase') == 'arming':
            fcu = self.bridge.state.get('fcu') or {}
            message = ('시동 상태를 확인하고 있습니다.'
                       if fcu.get('connected') and fcu.get('mode') == 'GUIDED'
                       else '자동 주행을 준비하고 있습니다.')
            if self.bridge.state.get('prearm_reason'):
                message = '차량 시동 조건 확인 중: ' + self.bridge.state['prearm_reason']
        return {**self.state, 'message': message, 'elapsed_seconds': round(elapsed),
                'arm_requested': self.arm_requested,
                'checks': startup_checks(self.bridge.state)}

    def available(self):
        from .offline_lock import ensure_no_discovery
        ensure_no_discovery()
        if self.manager.active or self.bridge.state.get('external_goal'):
            raise ValueError('실행 중인 Goal을 먼저 취소하세요.')

    async def retry_step(self, label, action):
        """Retry a failed preparation step, never the whole navigation launch."""
        for attempt in range(3):
            self.available()
            self.check_authority()
            try:
                return await action()
            except asyncio.CancelledError:
                raise
            except Exception as exc:
                if OVERRIDE in str(exc) or attempt == 2:
                    raise
                self.update('recovering', f'{label} 응답 확인 중: {exc} · '
                            f'{attempt+1}회 복구 재시도 중입니다. 센서·지도는 유지됩니다.')
                await asyncio.sleep(1 + attempt)

    async def prepare(self, recover=False, arm=True):
        if self.cancel_task and not self.cancel_task.done():
            raise ValueError('준비 취소 확인 중입니다. 완료 후 다시 시작하세요.')
        if self.state['phase'] == 'cancel_failed':
            raise ValueError('이전 시동 요청의 취소가 확인되지 않았습니다. 준비 취소를 다시 눌러 주세요.')
        if self.task and not self.task.done():
            return self.state
        self.available()
        s = await self.bridge.call('status', timeout=8)
        # Requests may overlap while awaiting fresh telemetry.
        if self.task and not self.task.done():
            return self.state
        self.available()
        fcu = s.get('fcu') or {}
        self.arm_requested = arm
        retrying = self.state.get('phase') in ('failed', 'canceled')
        if not recover and not retrying and not arm and location_ready(s) and not needs_recovery(s):
            self.update('localized', '경로 계산에 필요한 현재 위치·지도 확인 완료. 주행 허가를 기다립니다.')
            return self.state
        if (not recover and not retrying and location_ready(s)
                and fcu.get('connected') and fcu.get('armed')
                and fcu.get('mode') == 'GUIDED' and not needs_recovery(s)):
            self.update('ready', '이미 출발 준비가 완료되어 있습니다.')
            return self.state
        self.control_revision = s.get('control_revision', 0)
        self.request_id = uuid.uuid4().hex
        self.started_at = time.time()
        self.started_monotonic = time.monotonic()
        self.state = {}
        self.navigation_supervised = False
        self.navigation_started_at = None
        self.navigation_requested_ns = None
        self.navigation_seen_running = False
        self.navigation_invocation_id = None
        self.update('starting', '센서·지도 실행 상태를 확인합니다.')
        self.task = asyncio.create_task(self.run(recover=recover, arm=arm))
        return self.state

    def check_authority(self, state=None):
        state = self.bridge.state if state is None else state
        if state.get('control_revision', 0) != self.control_revision:
            raise RuntimeError(OVERRIDE)

    async def start_navigation(self):
        requested_ns = time.time_ns()
        await self.supervisor.start()
        self.navigation_supervised = True
        self.navigation_started_at = time.monotonic()
        self.navigation_requested_ns = requested_ns
        self.navigation_seen_running = False
        self.navigation_invocation_id = None

    async def check_navigation(self):
        health = getattr(self.supervisor, 'health', None)
        if not self.navigation_supervised or not health:
            return
        status = await health()
        active = status.get('ActiveState', '')
        process = status.get('process') or {}
        # systemctl start --no-block may return before the new invocation starts.
        if (self.navigation_requested_ns is not None
                and process.get('start_time_ns', 0) < self.navigation_requested_ns):
            process = {}
        invocation = status.get('InvocationID') or process.get('invocation_id')
        if (self.navigation_invocation_id and invocation
                and invocation != self.navigation_invocation_id):
            raise RuntimeError(OVERRIDE+' 주행 서비스가 다시 시작되어 새 준비 요청이 필요합니다.')
        if invocation and (self.navigation_requested_ns is None or process):
            self.navigation_invocation_id = invocation
        if active == 'active':
            self.navigation_seen_running = True
        if process.get('state') == 'failed':
            reason = str(process.get('reason') or '주행 프로세스가 시작 중 종료되었습니다.')
            self.state['startup_failure'] = process
            raise NavigationStartupFailure('지도·센서 주행 준비가 중단되었습니다: '+reason)
        ended = active in ('failed', 'inactive', 'deactivating', 'unknown', 'not-found')
        waited = (time.monotonic() - self.navigation_started_at
                  if self.navigation_started_at is not None else 0)
        if (process.get('state') == 'stopped'
                or (ended and (active == 'failed' or self.navigation_seen_running or waited >= 5))):
            detail = status.get('Result')
            suffix = ' ('+str(detail)+')' if detail and detail != 'success' else ''
            raise NavigationStartupFailure('주행 서비스가 준비 완료 전에 종료되었습니다'+suffix+'. 다시 준비하기 전에 시작 오류를 확인해 주세요.')

    def startup_disconnect(self, state):
        event = state.get('control_event') or {}
        revision = state.get('control_revision', 0)
        return (event.get('reason') == 'disconnected'
                and event.get('revision') == revision == self.control_revision + 1)

    async def wait_connection(self):
        """A service reconnect belongs to the current cancellable preparation."""
        deadline = time.monotonic() + min(60, self.wait_seconds)
        while True:
            s = await self.bridge.call('status', timeout=8)
            self.available()
            self.check_authority(s)
            if (s.get('fcu') or {}).get('connected'):
                return
            if time.monotonic() >= deadline:
                raise RuntimeError('Pixhawk 연결이 복구되지 않았습니다. 차량 전원·연결을 확인하세요.')
            self.update('localizing', '차량 재연결을 기다립니다. 연결되면 같은 요청으로 준비를 이어갑니다.')
            await asyncio.sleep(1)

    async def stop_navigation(self):
        await self.supervisor.stop()
        deadline = time.monotonic() + 165
        while await self.supervisor.status() not in ('inactive', 'failed'):
            self.available()
            self.check_authority()
            if time.monotonic() > deadline:
                raise RuntimeError('기존 주행 서비스 종료를 확인하지 못했습니다. 중복 실행하지 않았습니다.')
            await asyncio.sleep(1)
        self.available()
        self.check_authority()

    async def finish_failed_startup(self):
        """A new retry must not adopt a failed launch still shutting down."""
        health = getattr(self.supervisor, 'health', None)
        if not health or await self.supervisor.status() not in ('active', 'deactivating', 'failed'):
            return
        process = (await health()).get('process') or {}
        began = process.get('start_time_ns', 0)
        if process.get('state') != 'failed' or not 0 < began < int(self.started_at*1e9):
            return
        s = await self.bridge.call('status', timeout=8)
        self.available()
        self.check_authority(s)
        if (s.get('fcu') or {}).get('connected'):
            await self.retry_step('시동 해제', lambda: self.bridge.call(
                'disarm_vehicle', request_id=self.request_id,
                control_revision=self.control_revision, timeout=75))
            await self.bridge.call('expect_navigation_restart', request_id=self.request_id,
                                   control_revision=self.control_revision, timeout=8)
        self.update('recovering', '이전 준비에서 종료 중인 주행 서비스를 정리하고 새로 준비합니다.')
        await self.stop_navigation()
        deadline = time.monotonic() + 15
        while True:
            inventory = await self.bridge.call('runtime', timeout=10)
            self.available()
            self.check_authority()
            if not any(any(key in name.lower() for key in (
                    'bt_navigator', 'mavros', 'realsense', 'camera', 'rplidar', 'rgbd_odometry', 'rtabmap'))
                       for name in inventory['nodes']):
                return
            if time.monotonic() >= deadline:
                raise RuntimeError('이전 센서·주행 프로세스 종료를 확인하지 못했습니다. 실행 상태를 확인한 뒤 다시 준비해 주세요.')
            await asyncio.sleep(1)

    async def restart_tracking(self):
        """Escalate failed tracking only during an operator preparation request."""
        self.available()
        self.check_authority()
        if await self.supervisor.status() not in ('active', 'failed'):
            raise RuntimeError('서비스가 관리하는 주행 런치만 자동 복구할 수 있습니다.')
        await self.retry_step('시동 해제', lambda: self.bridge.call(
            'disarm_vehicle', request_id=self.request_id,
            control_revision=self.control_revision, timeout=75))
        s = await self.bridge.call('status', timeout=8)
        self.available()
        self.check_authority(s)
        if not (s.get('fcu') or {}).get('connected') or s['fcu'].get('armed'):
            raise RuntimeError('시동 해제가 확인되지 않아 주행 런치를 재시작하지 않았습니다.')
        has_session = 'localization_session_id' in s
        previous_session = s.get('localization_session_id')
        await self.bridge.call('expect_navigation_restart', request_id=self.request_id,
                               control_revision=self.control_revision, timeout=8)
        self.update('recovering', '위치 추적이 복구되지 않아 주행 서비스를 종료합니다. 저장된 지도는 보존됩니다.')
        await self.stop_navigation()
        self.update('recovering', '센서·위치 추정을 새로 시작하고 지도와 다시 정합합니다. 이전 목적지는 재개하지 않습니다.')
        await self.start_navigation()
        if not has_session:
            await asyncio.sleep(6)  # Compatibility with older diagnostic bridges.
            return
        deadline = time.monotonic() + min(90, self.wait_seconds)
        while time.monotonic() < deadline:
            await self.check_navigation()
            fresh = await self.bridge.call('status', timeout=8)
            self.available()
            self.check_authority(fresh)
            session = fresh.get('localization_session_id')
            if session and session != previous_session and not navigation_restart_needed(fresh):
                return
            self.update('recovering', '새 위치 추정의 시작을 기다립니다. 현재 위치가 확인되면 같은 준비를 이어갑니다.')
            await asyncio.sleep(1)
        raise RuntimeError('새 위치 추정의 시작을 확인하지 못했습니다. 주행 서비스의 시작 상태를 확인해 주세요.')

    async def run(self, recover=False, arm=True):
        recovered = False
        arm_failures = 0
        restarted = False
        fault_since = None
        position_wait_since = None
        previous_session = None
        camera_retry_session = None
        camera_retry_at = None
        try:
            if self.thermal:
                await self.thermal.wait_ready(lambda message: self.update('starting', message))
                self.available()
                self.check_authority()
            await self.finish_failed_startup()
            unit = await self.supervisor.status()
            if unit == 'deactivating':
                # An AI request may already have asked systemd to stop the
                # old launch. Do not queue a new start and monitor its old
                # invocation as though it were the preparation's own launch.
                self.update('recovering', '이전 주행 서비스가 종료되면 같은 요청으로 출발 준비를 이어갑니다.')
                deadline = time.monotonic() + 165
                while unit == 'deactivating':
                    self.available()
                    self.check_authority()
                    if time.monotonic() >= deadline:
                        raise RuntimeError('이전 주행 서비스 종료를 확인하지 못했습니다.')
                    await asyncio.sleep(1)
                    unit = await self.supervisor.status()
            inventory = await self.retry_step('실행 프로세스 확인', lambda: self.bridge.call('runtime', timeout=10))
            nodes = inventory['nodes']
            if any('mapping' in n or n.endswith('/rtabmapviz') for n in nodes):
                raise RuntimeError('매핑이 실행 중입니다. 매핑을 정상 종료한 뒤 주행을 준비하세요.')
            unit = await self.supervisor.status()
            if unit in ('active', 'activating'):
                self.navigation_supervised = True
                self.navigation_started_at = time.monotonic()
                self.navigation_seen_running = unit == 'active'
            if unit not in ('active', 'activating') and not any(n.endswith('/bt_navigator') for n in nodes):
                sensors = [n for n in nodes if any(k in n.lower() for k in
                           ('mavros', 'realsense', 'camera', 'rplidar', 'rgbd_odometry', 'rtabmap'))]
                if sensors:
                    raise RuntimeError('별도 센서 런치가 실행 중입니다. 서비스 첫 전환 전에 기존 센서 런치를 종료하세요: '
                                       + ', '.join(sensors[:4]))
                previous_session = self.bridge.state.get('localization_session_id')
                await self.retry_step('주행 서비스 시작', self.start_navigation)
            if recover:
                await self.wait_connection()
                self.update('recovering', '실패한 주행의 시동을 해제하고 센서 입력을 다시 확인합니다. 지도와 센서는 유지됩니다.')
                await self.retry_step('시동 해제', lambda: self.bridge.call('disarm_vehicle', request_id=self.request_id, control_revision=self.control_revision, timeout=75))
            self.update('localizing', '센서 수신·지도 정합을 기다립니다. 준비되면 GUIDED 전환과 시동을 진행합니다.' if arm else
                        '경로 계산을 위해 센서·지도와 현재 위치를 확인합니다. 시동은 주행 허가 후 진행합니다.')
            deadline = time.monotonic()+self.wait_seconds
            while time.monotonic() < deadline:
                await self.check_navigation()
                s = await self.retry_step('차량 상태 수신', lambda: self.bridge.call('status', timeout=8))
                self.available()
                await self.check_navigation()
                self.check_authority(s)
                if previous_session and s.get('localization_session_id') in (None, previous_session):
                    self.update('localizing', '새 위치추정 세션의 센서 상태를 기다립니다.')
                    await asyncio.sleep(.5)
                    continue
                previous_session = None
                if s.get('map_received') and not s.get('map_match'):
                    raise RuntimeError('현재 navigation의 지도와 웹 지도 설정이 다릅니다.')
                self.state['checks'] = startup_checks(s)
                self.update('recovering' if recover else 'localizing', startup_message(s, arm))
                ext = s.get('external_navigation') or {}
                if camera_restart_allowed(s):
                    session = s['localization_session_id']
                    if session != camera_retry_session:
                        self.update('recovering', '카메라 위치 추적이 20초간 실패해 카메라를 한 번 다시 연결합니다.')
                        result = await self.bridge.call('recover_startup_camera',
                            request_id=self.request_id, control_revision=self.control_revision,
                            session_id=session, timeout=15)
                        if result.get('requested') or result.get('already_requested'):
                            camera_retry_session, camera_retry_at = session, time.monotonic()
                    elif time.monotonic()-camera_retry_at >= 45:
                        raise RuntimeError('카메라 재연결 후에도 영상에서 위치를 추적할 수 없습니다. 깊이 영상과 카메라 시야를 확인해 주세요.')
                    await asyncio.sleep(1)
                    continue
                # Resolve from fresh server-side telemetry on EVERY request;
                # a stale browser must not select the wrong startup procedure.
                if not recover and needs_recovery(s):
                    recover = True
                    await self.wait_connection()
                    self.update('recovering', '이전 오류·시동 상태를 정리합니다. 시동 해제 후 위치 전송과 주행 준비를 다시 확인합니다.')
                    await self.retry_step('시동 해제', lambda: self.bridge.call('disarm_vehicle', request_id=self.request_id, control_revision=self.control_revision, timeout=75))
                    await asyncio.sleep(.3)
                    continue
                if navigation_restart_needed(s):
                    if restarted:
                        raise RuntimeError('위치를 다시 확인하지 못했습니다. 차량을 멈춘 뒤 다시 준비해 주세요.')
                    await self.restart_tracking()
                    restarted, recovered, fault_since = True, False, None
                    continue
                if recover and not location_ready(s) and not (ext.get('fresh') and ext.get('fault_latched')):
                    # A cold RTAB database can take longer than the tracking recovery
                    # window to produce even one frame. Allow the newly launched
                    # process to initialize before timing failed registration attempts.
                    if (s.get('waiting_first_map_frame') and self.navigation_requested_ns is not None
                            and self.navigation_started_at is not None
                            and time.monotonic()-self.navigation_started_at < 90):
                        position_wait_since = None
                        self.update('recovering', '지도 DB에서 첫 현장 영상을 처리하고 있습니다.')
                        await asyncio.sleep(1)
                        continue
                    position_wait_since = position_wait_since or time.monotonic()
                    if time.monotonic() - position_wait_since >= (60 if restarted else 30):
                        if restarted:
                            raise RuntimeError('새 위치를 확인하지 못했습니다. 차량을 멈추고 주변 시야를 확보한 뒤 다시 준비해 주세요.')
                        await self.restart_tracking()
                        restarted, recovered, fault_since, position_wait_since = True, False, None, None
                        continue
                else:
                    position_wait_since = None
                if ext.get('fresh') and ext.get('fault_latched') and not ext.get('automatic_recovery_pending'):
                    fault_since = fault_since or time.monotonic()
                    if recover and not restarted and (recovered or time.monotonic() - fault_since >= 30):
                        await self.restart_tracking()
                        restarted, recovered, fault_since = True, False, None
                        continue
                    if not recover or recovered or (restarted and time.monotonic() - fault_since >= 30):
                        raise RuntimeError(startup_message(s) + ' 센서·지도는 유지됩니다. 오류 복구·다시 준비를 사용할 수 있습니다.')
                    result = await self.retry_step('위치·속도 전송 복구', lambda: self.bridge.call('recover_externalnav', request_id=self.request_id, control_revision=self.control_revision, timeout=15))
                    recovered = bool(result.get('success'))
                    if recovered:
                        self.update('recovering', '위치·속도 전송을 다시 연결했습니다. Pixhawk 준비와 정지 해제를 확인합니다.')
                    else:
                        self.update('recovering', '안정된 센서 입력을 기다립니다: ' + result.get('message', ''))
                    await asyncio.sleep(1)
                    continue
                fault_since = None
                if recover and 'acknowledge_tracking_stop required' in s.get('reason', '') and ext.get('fresh') and ext.get('ready'):
                    result = await self.retry_step('주행 정지 상태 해제', lambda: self.bridge.call('acknowledge_tracking_stop', request_id=self.request_id, control_revision=self.control_revision, timeout=15))
                    self.update('recovering', '정지 상태 해제 확인: ' + result.get('message', ''))
                    await asyncio.sleep(1)
                    continue
                # Destination confirmation also owns position recovery. It may
                # disarm and rebuild tracking, but must never acquire permission
                # to arm or move while calculating the route.
                if not arm:
                    if location_ready(s):
                        self.update('localized', '현재 위치·지도 확인을 마쳤습니다. 경로를 계산한 뒤 주행 허가를 기다립니다.')
                        return
                    self.update('recovering' if recover else 'localizing',
                                '현재 위치를 다시 확인하고 있습니다. 확인되면 같은 목적지의 경로 계산을 이어갑니다. 시동은 주행 허가 후 진행합니다.')
                    await asyncio.sleep(1)
                    continue
                fcu = s.get('fcu') or {}
                if location_ready(s) and fcu.get('connected') and s.get('stationary'):
                    self.update('arming', '정지·주행 준비 확인 완료. GUIDED 모드와 시동 상태를 확인합니다.')
                    try:
                        await self.bridge.call('prepare_vehicle', request_id=self.request_id, control_revision=self.control_revision, timeout=60)
                    except asyncio.CancelledError:
                        raise
                    except Exception as exc:
                        if OVERRIDE in str(exc):
                            raise
                        self.check_authority()
                        # A timed-out command may still be executing. Confirm
                        # cancellation before issuing a new request identity.
                        try:
                            await self.bridge.call('cancel_prepare_vehicle', request_id=self.request_id, control_revision=self.control_revision, timeout=75)
                        except Exception as cancel_error:
                            self.update('cancel_failed', f'{exc} / 시동 요청 취소 미확인: {cancel_error}')
                            return
                        arm_failures += 1
                        # A confirmed FCU rejection for converging visual yaw
                        # is different from an unknown command timeout. Keep
                        # one approval, with a bounded number of cleaned retries.
                        converging = ('FCU가 시동 요청을 거절' in str(exc)
                                      and transient_prearm(self.bridge.state))
                        limit = 12 if converging else 3
                        if arm_failures >= limit or time.monotonic() >= deadline:
                            self.update('failed', f'GUIDED·시동 확인 실패: {exc}. 미완료 요청은 정리했습니다. 원인을 확인한 뒤 다시 준비할 수 있습니다.')
                            return
                        self.request_id = uuid.uuid4().hex
                        self.update('recovering', '차량과 카메라의 방향 추정이 일치하기를 기다립니다. 주행 허가는 유지되며 취소할 수 있습니다.' if converging else
                                    f'시동 응답을 다시 확인합니다: {exc} ({arm_failures}/{limit-1}).')
                        await asyncio.sleep(5 if converging else 1)
                        continue
                    self.update('ready', '출발 준비를 마쳤습니다.')
                    return
                await asyncio.sleep(1)
            raise RuntimeError('아직 주행 준비가 완료되지 않았습니다. 지도·센서 상태 확인 후 다시 준비를 누르세요. 런치는 유지됩니다.')
        except asyncio.CancelledError:
            pass  # cancel() owns the acknowledgement and final state.
        except Exception as exc:
            if (OVERRIDE in str(exc) and self.startup_disconnect(self.bridge.state)):
                # The service exit can revoke FCU telemetry just before its
                # failure report arrives. Prefer that confirmed cause once.
                try:
                    await self.check_navigation()
                except NavigationStartupFailure as startup_error:
                    exc = startup_error
                except Exception:
                    pass  # Unconfirmed launch health cannot replace authority.
            changed = self.bridge.state.get('control_revision', 0) != self.control_revision
            startup_disconnect = isinstance(exc, NavigationStartupFailure) and self.startup_disconnect(self.bridge.state)
            if OVERRIDE in str(exc) or (changed and not startup_disconnect):
                disconnected = self.startup_disconnect(self.bridge.state)
                self.update('canceled', '차량 연결이 끊겨 준비를 중단했습니다. 연결을 확인한 뒤 다시 준비해 주세요.'
                            if disconnected else OVERRIDE + ' 현재 시동·모드를 유지합니다. 필요할 때 다시 준비를 누르세요.')
                return
            if self.state.get('phase') == 'arming':
                try:
                    await self.bridge.call('cancel_prepare_vehicle', request_id=self.request_id, control_revision=self.control_revision, timeout=75)
                except Exception as cancel_error:
                    self.update('cancel_failed', f'{exc} / 시동 요청 취소 미확인: {cancel_error}')
                    return
            self.update('failed', str(exc))

    async def cancel(self):
        if self.cancel_task and not self.cancel_task.done():
            return self.state
        if not self.request_id or self.state.get('phase') in ('ready', 'idle', 'canceled'):
            return self.state
        self.available()
        self.update('canceling', '준비를 취소하고 미완료 시동 요청을 확인합니다. 센서와 지도는 유지됩니다.')
        if self.task and not self.task.done():
            self.task.cancel()
        self.cancel_task = asyncio.create_task(self._cancel())
        return self.state

    async def _cancel(self):
        if self.task and not self.task.done():
            self.task.cancel()
            try:
                await self.task
            except asyncio.CancelledError:
                pass
        try:
            result = await self.bridge.call('cancel_prepare_vehicle', request_id=self.request_id, control_revision=self.control_revision, timeout=75)
            armed = (result or {}).get('armed')
            self.update('canceled', '준비를 취소했습니다. 센서·지도는 유지되어 다시 준비할 수 있습니다.'
                        + (' 기존 시동 상태는 유지됩니다.' if armed else ' 시동 꺼짐을 확인했습니다.' if armed is False else ' 차량 연결 상태를 확인하세요.'))
        except Exception as exc:
            self.update('cancel_failed', '준비 취소를 확인하지 못했습니다: ' + str(exc))

    async def disarm(self):
        if self.task and not self.task.done():
            await self.cancel()
        if self.cancel_task and not self.cancel_task.done():
            await self.cancel_task
        await self.manager.cancel()
        if self.manager.runner and not self.manager.runner.done():
            await asyncio.wait_for(asyncio.shield(self.manager.runner), 25)
        result = await self.bridge.call('disarm_vehicle', timeout=75)
        self.update('idle', '시동을 해제했습니다. 센서와 지도는 유지됩니다.')
        return result

    async def close(self):
        if self.task and not self.task.done():
            await self.cancel()
        if self.cancel_task and not self.cancel_task.done():
            await self.cancel_task


def startup_checks(s):
    fcu = s.get('fcu') or {}
    ext = s.get('external_navigation') or {}
    return [
        {'id': 'vehicle', 'label': '차량 연결', 'ok': bool(fcu.get('connected'))},
        {'id': 'camera', 'label': '카메라 영상', 'ok': s.get('camera_age') is not None and s['camera_age'] < 3},
        {'id': 'location', 'label': '현재 위치', 'ok': position_known(s)},
        {'id': 'departure', 'label': '출발 준비', 'ok': bool(location_ready(s)
            and fcu.get('connected') and fcu.get('armed') and fcu.get('mode') == 'GUIDED'
            and ext.get('fresh') and ext.get('ready') and not ext.get('fault_latched')
            and not s.get('reason', '').startswith('stop_latched:'))},
    ]


def startup_message(s, arm=True):
    ext = s.get('external_navigation') or {}
    if ext.get('fresh') and ext.get('fault_latched'):
        return '현재 위치를 다시 확인하고 있습니다. 확인이 끝나면 준비를 이어갑니다.'
    if not (s.get('fcu') or {}).get('connected'):
        return '차량에 연결하고 있습니다.'
    if not s.get('map_received'):
        return '저장된 지도를 불러오고 있습니다. 지도 크기에 따라 시간이 걸릴 수 있습니다.'
    if s.get('startup_camera_failed'):
        return '카메라 영상은 들어오지만 연속 영상에서 위치를 추적하지 못하고 있습니다.'
    if not s.get('pose'):
        return '지도에서 현재 위치를 확인하고 있습니다.'
    if not s.get('ready'):
        return '위치와 주행 상태가 안정되는지 확인하고 있습니다.'
    if not s.get('stationary'):
        return '차량이 멈춰 있는지 확인하고 있습니다. 확인되면 준비가 자동으로 이어집니다.'
    return ('현재 위치 확인을 마쳤습니다. 시동을 준비합니다.' if arm else
            '현재 위치 확인을 마쳤습니다. 경로를 계산한 뒤 주행 허가를 기다립니다.')


def transient_prearm(s):
    reason = s.get('prearm_reason', '')
    age = s.get('prearm_age')
    return bool(age is not None and age < 10 and 'VisOdom' in reason
                and 'yaw diff' in reason)


def preparation_failure(message):
    """Expose the needed action, retaining raw reasons in preparation events."""
    if OVERRIDE in message:
        return '차량 조작이 감지되어 준비를 멈췄습니다. 다시 준비하려면 버튼을 눌러 주세요.'
    if 'dictionary incomplete' in message:
        return '지도 위치 인식 데이터 준비에 실패했습니다. 특징 사전 복구가 필요합니다.'
    if '지도' in message and '다릅니다' in message:
        return '차량의 지도와 화면의 지도가 다릅니다. 지도 설정을 확인해 주세요.'
    if '매핑' in message or '별도 센서' in message:
        return '다른 지도·센서 작업이 실행 중입니다. 해당 작업을 종료한 뒤 다시 준비해 주세요.'
    if '취소 미확인' in message or '취소를 확인하지' in message:
        return '준비 중단을 아직 확인하지 못했습니다. 준비 취소를 다시 눌러 주세요.'
    if 'Pixhawk 연결' in message:
        return '차량 연결이 복구되지 않았습니다. 차량 전원과 연결 상태를 확인해 주세요.'
    if 'FCU' in message or '시동 확인 실패' in message:
        return '차량이 시동을 허용하지 않았습니다. ' + message
    return '출발 준비를 마치지 못했습니다. ' + message


def needs_recovery(s):
    ext = s.get('external_navigation') or {}
    return bool(
        navigation_restart_needed(s)
        or 'acknowledge_tracking_stop required' in s.get('reason', '')
        or (ext.get('fresh') and (
            (ext.get('fault_latched') and not ext.get('automatic_recovery_pending'))
            or ext.get('reason') == 'need connected disarmed startup'))
    )


def navigation_restart_needed(s):
    reason = s.get('reason', '')
    return reason.startswith('stop_latched:') and 'operator restart required' in reason
