"""Stationary-only time sharing of navigation and local AI on an 8 GB Jetson."""
import asyncio
import fcntl
import hashlib
import math
import time
from pathlib import Path
import yaml
from .thermal import ThermalGuard


class NavigationTransitionError(RuntimeError):
    """Navigation has not yet released the resources needed for local inference."""


class EdgeResources:
    def __init__(self, bridge, runtime, catalog):
        self.bridge, self.runtime, self.catalog = bridge, runtime, catalog
        self.inference_active = False
        self.memory_blocked = False
        self.phase = 'idle'
        self.message = '로컬 AI 대기 중'
        self.preload_task = None
        self._preload_canceling = False
        self.warmup_error = None
        self.warmup_reason = None
        self.thermal = ThermalGuard()
        if self.runtime:
            self.runtime.thermal = self.thermal

    def snapshot(self):
        return {'phase': self.phase, 'message': self.message, 'busy': self.inference_active,
                'memory_blocked': self.memory_blocked, 'thermal': self.thermal.snapshot(),
                'preloading': bool(self.preload_task and not self.preload_task.done()),
                'warmup_error': self.warmup_error, 'warmup_reason': self.warmup_reason}

    def start_preload(self, ai, idle):
        if (not self.runtime or getattr(ai, 'provider', None) != 'ollama'
                or (self.preload_task and not self.preload_task.done())):
            return
        self._preload_canceling = False
        self.preload_task = asyncio.create_task(self._preload(ai, idle))

    async def cancel_preload(self):
        task = self.preload_task
        if not task or task is asyncio.current_task() or task.done():
            return
        if not self._preload_canceling:
            self._preload_canceling = True
            task.cancel()
        # Keep the admission lock until the HTTP worker and model eviction
        # have finished, even if a second UI cancellation arrives meanwhile.
        pending = asyncio.gather(task, return_exceptions=True)
        cancelled = False
        while not pending.done():
            try:
                await asyncio.shield(pending)
            except asyncio.CancelledError:
                cancelled = True
        pending.result()
        if cancelled:
            raise asyncio.CancelledError

    async def _preload_guard(self, idle):
        if not idle() or self.runtime.state.get('phase') not in ('idle', 'failed', 'canceled'):
            return 'request_or_preparation_active'
        if await self.runtime.supervisor.status() not in ('inactive', 'failed'):
            return 'navigation_service_running'
        state = await self.bridge.call('status', timeout=8)
        fcu = state.get('fcu')
        if (state.get('external_goal')
                or state.get('navigation') in ('accepting', 'executing', 'canceling')):
            return 'vehicle_goal_active'
        if fcu and fcu.get('armed') is not False:
            return 'vehicle_armed_or_state_unknown'
        inventory = await self.bridge.call('runtime', timeout=8)
        nodes = inventory.get('nodes') if isinstance(inventory, dict) else None
        if not isinstance(nodes, list) or any(not isinstance(node, str) for node in nodes):
            raise RuntimeError('모델 사전 준비를 위한 ROS 실행 상태를 확인하지 못했습니다.')
        control_nodes = ('mavros', 'mavros_node', 'bt_navigator', 'planner_server',
                         'controller_server', 'collision_monitor', 'rgbd_odometry',
                         'rtabmap', 'slam_toolbox', 'visual_slam_node',
                         'pixhawk_command_adapter_node')
        if any(node.rsplit('/', 1)[-1] in control_nodes for node in nodes):
            return 'vehicle_or_mapping_nodes_running'
        if not idle() or self.runtime.state.get('phase') not in ('idle', 'failed', 'canceled'):
            return 'request_or_preparation_active'
        self.warmup_reason = ('navigation_inactive_no_control_nodes_fcu_disarmed' if fcu
                              else 'navigation_inactive_no_control_nodes_fcu_unobserved')
        return None

    async def _preload(self, ai, idle):
        from .offline_lock import lock_path
        self.warmup_error = None
        owns_lock = False
        loading = False
        try:
            async with ai.local_lock:
                owns_lock = True
                from .local_ai import preload_model
                path = lock_path()
                path.parent.mkdir(parents=True, exist_ok=True)
                with path.open('a') as lock:
                    try:
                        # Normal requests also take a shared discovery check,
                        # then wait on ai.local_lock instead of being rejected.
                        fcntl.flock(lock, fcntl.LOCK_SH | fcntl.LOCK_NB)
                    except BlockingIOError:
                        self.warmup_reason = 'offline_discovery_running'
                        return
                    reason = await self._preload_guard(idle)
                    if reason:
                        self.warmup_reason = reason
                        return
                    def cooling(message):
                        self.phase, self.message = 'cooling', message
                    await self.thermal.wait_ready(cooling)
                    # Cooling and telemetry checks can yield to an operator
                    # request. Preloading never stops navigation or disarms.
                    reason = await self._preload_guard(idle)
                    if reason:
                        self.warmup_reason = reason
                        self.phase, self.message = 'idle', '모델 사전 준비를 건너뛰었습니다.'
                        return
                    self.inference_active = True
                    loading = True
                    self.phase, self.message = 'preloading', '대화 모델을 메모리에 준비하고 있습니다.'
                    await preload_model(ai.llm, thermal=self.thermal)
                    self.phase, self.message = 'idle', '대화 모델 대기 · 주행 준비 전 자동 해제'
        except asyncio.CancelledError:
            if owns_lock:
                self.phase, self.message = 'idle', '모델 사전 준비를 취소했습니다.'
            raise
        except Exception as error:
            self.warmup_error = str(error)[:400]
            self.phase, self.message = 'idle', '모델 사전 준비를 완료하지 못했습니다. 요청할 때 다시 준비합니다.'
        finally:
            if loading:
                self.inference_active = False

    async def release(self):
        from .local_ai import evict_models
        await self.cancel_preload()
        try:
            await evict_models()
        except Exception:
            self.memory_blocked = True
            self.phase, self.message = 'release_failed', '모델 정리를 확인하지 못했습니다. 다시 준비하면 메모리 해제를 재시도합니다.'
            raise
        else:
            self.memory_blocked = False
            self.phase, self.message = 'idle', 'AI 모델 메모리 해제 완료'

    def checkpoint(self, state, scan=None):
        from rover_navigation.resume_state import boot_id, scans_agree
        path = self.catalog.map_yaml.parent/'ai_resume_pose.yaml'
        # Never leave a previous successful handoff behind after an invalid one.
        path.unlink(missing_ok=True)
        pose = state.get('pose')
        if (not pose or not state.get('ready') or not state.get('map_match')
                or not state.get('stationary') or state.get('external_goal')
                or state.get('navigation') in ('accepting', 'executing', 'canceling')
                or not all(math.isfinite(pose[k]) for k in ('x', 'y', 'yaw'))):
            return
        directory = self.catalog.map_yaml.parent
        profile_file = directory/'profile.yaml'
        profile = yaml.safe_load(profile_file.read_text()) if profile_file.exists() else {}
        choice = (profile or {}).get('database')
        if choice:
            database = (directory/Path(choice).expanduser()).resolve()
        else:
            candidates = [directory/name for name in ('rtabmap.db', 'map.db')
                          if (directory/name).is_file()]
            if len(candidates) != 1:
                raise RuntimeError('복귀 위치 저장에 사용할 지도 DB를 확인할 수 없습니다.')
            database = candidates[0].resolve()
        stat = database.stat()
        data = {'enabled': True, 'frame_id': 'map', 'base_frame_id': 'base_link',
            'expires_at': time.time()+1800,
            'source': {'database': str(database), 'size': stat.st_size, 'mtime_ns': stat.st_mtime_ns,
                       'occupancy_sha256': hashlib.sha256(self.catalog.map_yaml.read_bytes()).hexdigest()},
            'pose': [pose['x'], pose['y'], 0., 0., 0., pose['yaw']]}
        localization = state.get('localization') or {}
        remaining = (localization.get('remaining_distance_m', 0.)
                     if (localization.get('native_registration') is True
                         or localization.get('restored') is True) else 0.)
        if (isinstance(remaining, (int, float)) and math.isfinite(remaining)
                and 0 < remaining <= 30. and scans_agree(scan, scan)):
            data.update(resume_version=1, boot_id=boot_id(),
                        captured_monotonic=time.monotonic(), stationary_verified=True, scan=scan,
                        distance_budget_m=remaining)
        temporary = path.with_suffix('.tmp')
        temporary.write_text(yaml.safe_dump(data, allow_unicode=True))
        temporary.replace(path)

    async def suspend_navigation(self):
        if not self.runtime:
            raise RuntimeError('로컬 추론에는 서비스 관리 모드가 필요합니다.')
        self.phase, self.message = 'releasing_navigation', '정지·시동 해제 후 주행 메모리를 비우고 있습니다.'
        s = await self.bridge.call('status', timeout=8)
        if s.get('external_goal') or s.get('navigation') in ('accepting', 'executing', 'canceling'):
            raise RuntimeError('주행 중에는 로컬 AI를 실행하지 않습니다. 임무를 먼저 취소하세요.')
        unit = await self.runtime.supervisor.status()
        if unit == 'deactivating':
            self.message = '이전 주행 서비스가 종료되면 대화를 이어갑니다.'
            unit = await self.wait_for_navigation_stop()
            if unit not in ('inactive', 'failed'):
                raise NavigationTransitionError('새 주행 준비가 진행 중입니다. 준비가 끝나면 대화를 다시 요청해 주세요.')
        if unit == 'active':
            # Explicit mission inference is a stop/disarm boundary, not a
            # pause/resume operation. The next drive validates the handoff and re-arms.
            await self.bridge.call('disarm_vehicle', timeout=75)
            s = await self.bridge.call('status', timeout=8)
            if not (s.get('fcu') or {}).get('connected') or s['fcu']['armed']:
                raise RuntimeError('시동 해제 확인 전에는 주행 프로세스를 내리지 않습니다.')
            snapshot = await self.bridge.call('resume_snapshot', timeout=8)
            self.checkpoint(snapshot, snapshot.get('scan'))
            try:
                await self.runtime.supervisor.stop()
                deadline = time.monotonic() + 165
                while await self.runtime.supervisor.status() not in ('inactive', 'failed'):
                    if time.monotonic() > deadline:
                        raise NavigationTransitionError('주행 서비스 종료를 기다리는 시간이 초과됐습니다.')
                    await asyncio.sleep(0.5)
            except BaseException:
                (self.catalog.map_yaml.parent/'ai_resume_pose.yaml').unlink(missing_ok=True)
                raise
            self.runtime.update('idle', '로컬 AI 사용을 위해 시동·주행 서비스를 정리했습니다. 다음 이동 시 저장 위치와 센서를 확인합니다.')
        elif unit not in ('inactive', 'failed'):
            raise NavigationTransitionError('주행 서비스가 시작 중입니다. 준비가 끝나면 대화를 다시 요청해 주세요.')
        elif (s.get('fcu') or {}).get('armed'):
            raise RuntimeError('별도 실행된 차량이 시동 상태입니다. 시동을 해제한 뒤 요청하세요.')
        # DDS may retain a departed participant until its lease expires. An
        # inactive systemd unit alone does not establish that the graph is clear.
        deadline = time.monotonic() + 35
        while True:
            inventory = await self.bridge.call('runtime', timeout=10)
            remaining = [n for n in inventory['nodes'] if n.endswith(('/bt_navigator','/rgbd_odometry','/rtabmap'))]
            if not remaining:
                break
            if await self.runtime.supervisor.status() not in ('inactive','failed'):
                raise NavigationTransitionError('주행 준비가 다시 시작되어 로컬 AI를 대기합니다.')
            if time.monotonic() >= deadline:
                raise RuntimeError('별도 주행·매핑 노드가 남아 있어 AI와 동시 실행하지 않았습니다. '+', '.join(sorted(set(remaining))))
            self.message = '주행 노드 종료를 확인한 뒤 로컬 AI를 시작합니다.'
            await asyncio.sleep(1)
        def cooling(message):
            self.phase, self.message = 'cooling', message
        await self.thermal.wait_ready(cooling)
        self.phase, self.message = 'inference', 'Jetson 로컬 모델이 추론 중입니다.'

    async def wait_for_navigation_stop(self):
        deadline = time.monotonic() + 165
        while True:
            state = await self.runtime.supervisor.status()
            if state != 'deactivating':
                return state
            if time.monotonic() > deadline:
                raise NavigationTransitionError('주행 서비스 종료를 기다리는 시간이 초과됐습니다.')
            await asyncio.sleep(0.5)
