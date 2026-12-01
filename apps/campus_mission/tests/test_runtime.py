import asyncio

import pytest

from campus_mission.runtime import Runtime


def test_compact_readiness_requires_all_underlying_location_and_drive_checks():
    from campus_mission.runtime import startup_checks
    state = {'connected': True, 'ready': True, 'pose': {'x': 0., 'y': 0., 'yaw': 0.}, 'map_match': True, 'camera_age': .1,
             'fcu': {'connected': True, 'armed': True, 'mode': 'GUIDED'},
             'external_navigation': {'fresh': True, 'ready': True}}
    checks = startup_checks(state)
    assert len(checks) == 4 and all(c['ok'] for c in checks)
    state['external_navigation']['fault_latched'] = True
    checks = {c['id']: c['ok'] for c in startup_checks(state)}
    assert checks['vehicle'] and checks['camera']
    assert not checks['location'] and not checks['departure']


def test_position_check_and_departure_check_follow_separate_evidence():
    from campus_mission.runtime import startup_checks
    state = {'connected': True, 'map_match': True, 'pose_valid': True,
             'pose': {'x': 21., 'y': -17., 'yaw': -1.5}, 'ready': False,
             'fcu': {'connected': True, 'armed': False, 'mode': 'MANUAL'}}
    checks = {c['id']: c['ok'] for c in startup_checks(state)}
    assert checks['location'] and not checks['departure']
    state.update(ready=True, pose_valid=False,
                 fcu={'connected': True, 'armed': True, 'mode': 'GUIDED'},
                 external_navigation={'fresh': True, 'ready': True})
    checks = {c['id']: c['ok'] for c in startup_checks(state)}
    assert not checks['location'] and not checks['departure']


def test_restart_required_stop_is_recovered_within_one_prepare(monkeypatch):
    async def run():
        b = Bridge()
        b.state.update(ready=False, reason='stop_latched: map correction jump; operator restart required')
        b.state['fcu']['armed'] = True
        class Service(Supervisor):
            current = 'active'
            async def status(self): return self.current
            async def stop(self):
                assert not b.state['fcu']['armed']
                b.calls.append('stop_service')
                self.current = 'inactive'
            async def start(self):
                self.current = 'active'
                b.calls.append('start_service')
                b.state.update(ready=True, reason='ready')
                b.state.update(fusion_status={'fresh': True, 'visual_reference': {'fault': False}},
                               external_navigation={'fresh': True, 'ready': True})
        async def no_wait(_): pass
        monkeypatch.setattr('campus_mission.runtime.asyncio.sleep', no_wait)
        r = Runtime(b, Manager(), Service())
        await r.prepare()
        await r.task
        assert r.state['phase'] == 'ready'
        assert b.calls.count('start_service') == 1
        assert b.calls.index('disarm_vehicle') < b.calls.index('stop_service') < b.calls.index('prepare_vehicle')
    asyncio.run(run())


@pytest.mark.parametrize('field', ['fault', 'disagreement_latched'])
def test_visual_disagreement_never_requires_navigation_restart(field):
    from campus_mission.runtime import navigation_restart_needed, needs_recovery
    state = {'fusion_status': {'fresh': True, 'visual_reference': {field: True}}}
    assert not navigation_restart_needed(state)
    assert not needs_recovery(state)
    state['reason'] = 'stop_latched: map correction jump; operator restart required'
    assert navigation_restart_needed(state)


def test_camera_startup_failure_requires_current_continuous_frames():
    from campus_mission.ros_worker import StartupCameraTracking
    camera = StartupCameraTracking()
    for second in range(21):
        camera.observe(second, second+.1, second % 3 != 0, 0)
        assert camera.failed(second+.1) == (second == 20)
    assert not camera.failed(23.)
    camera.observe(21., 24., True, 0)
    camera.observe(30., 24., True, 0)
    assert not camera.failed(24.)
    camera.observe(24., 24., True, 0)
    assert not camera.failed(24.)
    camera.observe(25., 25., False, 40)
    assert camera.failed_since is None


def test_cold_prepare_recovers_failed_camera_once_before_localizing(monkeypatch):
    from campus_mission.ros_worker import camera_restart_allowed

    async def run():
        b = Bridge()
        b.state.update(startup_camera_failed=True, ready=False, pose=None, pose_valid=False,
                       navigation='idle', external_goal=False, localization_session_id='boot-2')
        assert camera_restart_allowed(b.state)
        for change in ({'stationary': False}, {'external_goal': True}, {'pose_valid': True},
                       {'fcu': {'connected': True, 'armed': True}}, {'navigation': 'executing'},
                       {'startup_camera_failed': False}, {'localization_session_id': None}):
            assert not camera_restart_allowed({**b.state, **change})
        original = b.call
        supervisor = Supervisor()
        b.state['localization_session_id'] = 'boot-1'
        polls = 0
        async def call(op, **kwargs):
            nonlocal polls
            if op == 'status' and supervisor.started:
                b.state['localization_session_id'] = 'boot-2'
            if op == 'recover_startup_camera':
                assert kwargs['session_id'] == 'boot-2'
                b.calls.append(op)
                return {'requested': True}
            if op == 'status' and 'recover_startup_camera' in b.calls:
                polls += 1
                if polls == 3:
                    b.state.update(startup_camera_failed=False, ready=True, pose_valid=True,
                                   pose={'x': 0., 'y': 0., 'yaw': 0.})
            return await original(op, **kwargs)
        b.call = call
        async def no_wait(_): pass
        monkeypatch.setattr('campus_mission.runtime.asyncio.sleep', no_wait)
        r = Runtime(b, Manager(), supervisor)
        await r.prepare(arm=False)
        await r.task
        assert r.state['phase'] == 'localized'
        assert b.calls.count('recover_startup_camera') == 1
        assert 'prepare_vehicle' not in b.calls
    asyncio.run(run())


class Bridge:
    def __init__(self):
        self.calls = []
        self.nodes = []
        self.state = {'connected': True, 'ready': True, 'pose': {'x': 0., 'y': 0., 'yaw': 0.}, 'map_match': True,
                      'map_received': True, 'stationary': True,
                      'fcu': {'connected': True, 'armed': False, 'mode': 'HOLD'}}

    async def call(self, op, **args):
        self.calls.append(op)
        if op == 'runtime':
            return {'nodes': self.nodes}
        if op == 'status':
            return self.state
        if op == 'prepare_vehicle':
            self.state['fcu'].update(armed=True, mode='GUIDED')
        if op == 'disarm_vehicle':
            self.state['fcu'].update(armed=False, mode='HOLD')
        return self.state['fcu']


class Supervisor:
    started = 0

    async def status(self):
        return 'inactive'

    async def start(self):
        self.started += 1


class Manager:
    active = None
    runner = None

    async def cancel(self):
        pass


def test_one_prepare_survives_recorded_fcu_startup_and_waits_for_standstill(monkeypatch):
    from campus_mission.vehicle_authority import VehicleAuthority, rover_mode

    async def scenario():
        b, supervisor = Bridge(), Supervisor()
        authority = VehicleAuthority()
        samples = iter([
            {'connected': False, 'armed': False, 'mode': ''},
            {'connected': True, 'armed': False, 'mode': 'CMODE(0)'},
            {'connected': True, 'armed': False, 'mode': 'MANUAL'},
        ])
        original = b.call
        status_count = 0
        async def call(op, **args):
            nonlocal status_count
            if op == 'status':
                status_count += 1
                fcu = next(samples, {'connected': True, 'armed': False, 'mode': 'MANUAL'})
                authority.observe(fcu)
                b.state.update(fcu={**fcu, 'mode': rover_mode(fcu['mode'])},
                               control_revision=authority.revision, stationary=status_count >= 5)
            if op == 'prepare_vehicle':
                assert b.state['stationary'] and args['control_revision'] == 0
            return await original(op, **args)
        b.call = call
        r = Runtime(b, Manager(), supervisor)
        waits = []
        async def wait(_):
            waits.append(r.snapshot())
        monkeypatch.setattr('campus_mission.runtime.asyncio.sleep', wait)
        await r.prepare()
        await r.task
        assert r.state['phase'] == 'ready'
        assert supervisor.started == 1 and b.calls.count('prepare_vehicle') == 1
        assert any('자동으로 이어집니다' in s['message'] for s in waits)
        assert any(not c['ok'] for s in waits for c in s['checks'] if c['id'] == 'departure')
    asyncio.run(scenario())


def test_preparing_display_tracks_guided_ack_and_rejects_disconnected_arm_status():
    b = Bridge()
    r = Runtime(b, Manager(), Supervisor())
    r.update('arming', 'GUIDED 전환·시동')
    assert '자동 주행을 준비' in r.snapshot()['message']
    b.state['fcu']['mode'] = 'GUIDED'
    assert '시동 상태' in r.snapshot()['message']
    b.state['fcu'].update(connected=False, armed=True)
    assert not any(c['ok'] for c in r.snapshot()['checks'] if c['id'] == 'departure')


def test_planning_location_starts_sensors_without_mode_arm_or_fault_reset(monkeypatch):
    async def scenario():
        b=Bridge();original=b.call;count=0
        b.state.update(connected=True,pose=None,ready=False,stationary=False)
        b.state['external_navigation']={'fresh':True,'ready':False}
        async def call(op,**args):
            nonlocal count
            if op=='status':
                count+=1
                if count>=3:b.state.update(pose={'x':0.,'y':0.,'yaw':0.},ready=True,external_navigation={'fresh':True,'ready':True})
            return await original(op,**args)
        b.call=call
        async def no_wait(_):pass
        monkeypatch.setattr('campus_mission.runtime.asyncio.sleep',no_wait)
        s=Supervisor();r=Runtime(b,Manager(),s)
        await r.prepare(arm=False);await r.task
        assert r.state['phase']=='localized' and s.started==1
        assert set(b.calls)<= {'status','runtime'}
        assert not b.state['fcu']['armed'] and b.state['fcu']['mode']=='HOLD'
    asyncio.run(scenario())


@pytest.mark.parametrize('arm', [False, True])
@pytest.mark.parametrize('explicit_recovery', [False, True])
@pytest.mark.parametrize('cause', ['tracking_stop', 'map_jump'])
def test_reprepare_after_carrying_waits_for_verified_position_in_same_request(
        monkeypatch, arm, explicit_recovery, cause):
    async def no_wait(_): pass
    monkeypatch.setattr('campus_mission.runtime.asyncio.sleep', no_wait)

    async def scenario():
        b = Bridge(); b.nodes = ['/bt_navigator']
        b.state.update(ready=False, pose=None, pose_valid=False, localization_session_id='before-carry',
                       reason='stop_latched: acknowledge_tracking_stop required after recovery')
        b.state['fcu'].update(armed=True, mode='HOLD')
        b.state['external_navigation'] = {'fresh': True, 'ready': False, 'fault_latched': True,
                                          'coordinate_fault': True, 'automatic_recovery_pending': False}
        if cause == 'map_jump':
            b.state['reason'] = 'stop_latched: map correction jump; operator restart required'
        original = b.call
        new_samples = 0
        async def call(op, **args):
            nonlocal new_samples
            if op == 'status' and b.state['localization_session_id'] == 'after-carry':
                new_samples += 1
                if new_samples >= 4:
                    b.state.update(ready=True, reason='ready', pose_valid=True,
                                   pose={'x': 1., 'y': -2., 'yaw': .3})
            if op in ('recover_externalnav', 'acknowledge_tracking_stop'):
                assert not b.state['fcu']['armed']
                b.calls.append(op)
                if op == 'recover_externalnav':
                    b.state['external_navigation'].update(fault_latched=False, ready=True)
                else:
                    b.state.update(ready=True, reason='ready', pose_valid=True,
                                   pose={'x': 1., 'y': -2., 'yaw': .3})
                return {'success': True}
            if op == 'prepare_vehicle':
                assert arm and b.state['pose_valid']
            return await original(op, **args)
        b.call = call
        class Service(Supervisor):
            current = 'active'
            async def status(self): return self.current
            async def stop(self):
                assert not b.state['fcu']['armed']
                b.calls.append('stop_service'); self.current = 'inactive'
            async def start(self):
                self.current = 'active'; b.calls.append('start_service')
                b.state.update(localization_session_id='after-carry', reason='waiting_registration',
                               external_navigation={'fresh': True, 'ready': True, 'fault_latched': False})
        r = Runtime(b, Manager(), Service())
        await r.prepare(arm=arm, recover=explicit_recovery); await r.task
        assert r.state['phase'] == ('ready' if arm else 'localized')
        assert b.state['pose'] == {'x': 1., 'y': -2., 'yaw': .3}
        assert b.state['fcu']['armed'] == arm
        assert b.calls.count('prepare_vehicle') == int(arm) and 'navigate' not in b.calls
        assert b.calls.count('start_service') == int(cause == 'map_jump')
        if cause == 'map_jump':
            assert new_samples >= 4
        else:
            assert b.calls.index('disarm_vehicle') < b.calls.index('recover_externalnav') < b.calls.index('acknowledge_tracking_stop')
    asyncio.run(scenario())


def test_explicit_position_recovery_does_not_reuse_ready_fast_return(monkeypatch):
    async def no_wait(_): pass
    monkeypatch.setattr('campus_mission.runtime.asyncio.sleep', no_wait)
    async def scenario():
        b = Bridge(); b.nodes = ['/bt_navigator']
        b.state['fcu'].update(armed=True, mode='GUIDED')
        r = Runtime(b, Manager(), Supervisor())
        await r.prepare(recover=True, arm=False); await r.task
        assert r.state['phase'] == 'localized'
        assert b.calls.count('disarm_vehicle') == 1
        assert 'prepare_vehicle' not in b.calls and not b.state['fcu']['armed']
    asyncio.run(scenario())


@pytest.mark.parametrize('connected',[False,True])
@pytest.mark.parametrize('intervention',[False,True])
def test_new_retry_finishes_previous_failed_launch_before_starting_another(
        monkeypatch, connected, intervention):
    import time
    async def no_wait(_):pass
    monkeypatch.setattr('campus_mission.runtime.asyncio.sleep',no_wait)
    async def scenario():
        b=Bridge();b.nodes=['/bt_navigator','/camera/camera']
        # Tempting leftover ready telemetry must not short-circuit a retry of
        # the preparation that already reported this process's failure.
        b.state['fcu'].update(connected=connected,armed=connected)
        original=b.call;old_graph_polls=0
        async def call(op,**kwargs):
            nonlocal old_graph_polls
            if op=='runtime' and service.stopped and not service.starts:
                old_graph_polls+=1
                if old_graph_polls>=3:b.nodes=[]
            return await original(op,**kwargs)
        b.call=call
        class Service:
            current='active';stopped=False;starts=0;began=time.time_ns()-10_000_000_000
            async def status(self):return self.current
            async def health(self):
                return {'ActiveState':self.current,'process':{'state':'running' if self.starts else 'failed',
                    'start_time_ns':self.began,'reason':'previous localization initialization failed'}}
            async def stop(self):
                self.stopped=True;self.current='inactive'
                if intervention:
                    b.state.update(control_revision=1)
                    b.state['fcu'].update(armed=True,mode='MANUAL')
            async def start(self):
                assert self.stopped and not b.nodes
                self.starts+=1;self.current='active';self.began=time.time_ns()
                b.state.update(ready=True,pose={'x':0.,'y':0.,'yaw':0.},reason='ready')
                b.state['fcu'].update(connected=True,armed=False)
        service=Service();r=Runtime(b,Manager(),service)
        r.state={'phase':'failed','message':'previous localization initialization failed'}
        await r.prepare(arm=False);await r.task
        assert service.stopped and 'prepare_vehicle' not in b.calls and 'navigate' not in b.calls
        if intervention:
            assert r.state['phase']=='canceled' and service.starts==0
            assert b.state['fcu']['mode']=='MANUAL' and b.state['fcu']['armed']
        else:
            assert r.state['phase']=='localized' and service.starts==1 and old_graph_polls>=3
            assert b.calls.count('disarm_vehicle')==int(connected)
            assert not b.state['fcu']['armed']
    asyncio.run(scenario())


def test_explicit_recovery_starts_inactive_service_before_waiting_for_fcu():
    async def scenario():
        b=Bridge();b.state.update(ready=False,pose=None)
        b.state['fcu']['connected']=False
        service=Supervisor();original=b.call
        async def call(op,**kwargs):
            if op=='status' and service.started:
                b.state.update(ready=True,pose={'x':0.,'y':0.,'yaw':0.})
                b.state['fcu']['connected']=True
            return await original(op,**kwargs)
        b.call=call;r=Runtime(b,Manager(),service)
        await r.prepare(recover=True,arm=False);await r.task
        assert service.started==1 and r.state['phase']=='localized'
        assert b.calls.count('disarm_vehicle')==1 and 'prepare_vehicle' not in b.calls
    asyncio.run(scenario())


@pytest.mark.parametrize('outcome', ['continue', 'cancel', 'operator_change'])
def test_prepare_waits_for_existing_navigation_stop(monkeypatch, outcome):
    async def scenario():
        bridge = Bridge()
        bridge.state.update(ready=False, pose=None)
        bridge.nodes = ['/camera/camera']
        waiting = asyncio.Event()
        release = asyncio.Event()
        polls = 0

        class Service(Supervisor):
            current = 'deactivating'

            async def status(self):
                return self.current

            async def start(self):
                assert self.current == 'inactive'
                assert 'prepare_vehicle' not in bridge.calls
                assert bridge.nodes == []
                self.started += 1
                self.current = 'active'
                bridge.state.update(pose={'x': 0., 'y': 0., 'yaw': 0.}, ready=True)

        service = Service()
        runtime = Runtime(bridge, Manager(), service)

        async def wait_for_stop(seconds):
            nonlocal polls
            assert seconds == 1
            polls += 1
            if polls == 6:
                waiting.set()
                await release.wait()

        monkeypatch.setattr('campus_mission.runtime.asyncio.sleep', wait_for_stop)
        await runtime.prepare()
        request_id = runtime.request_id
        await asyncio.wait_for(waiting.wait(), 1)
        assert runtime.state['phase'] == 'recovering'
        assert '종료되면 같은 요청' in runtime.snapshot()['message']
        assert service.started == 0 and 'runtime' not in bridge.calls

        if outcome == 'cancel':
            await runtime.cancel()
            await runtime.cancel_task
        else:
            service.current = 'inactive'
            bridge.nodes = []
            if outcome == 'operator_change':
                bridge.state.update(control_revision=1, control_event={'reason': 'mode', 'revision': 1})
                bridge.state['fcu'].update(armed=True, mode='MANUAL')
            release.set()
            await runtime.task

        assert runtime.request_id == request_id
        if outcome == 'continue':
            assert service.started == 1
            assert runtime.state['phase'] == 'ready'
            assert bridge.calls.count('prepare_vehicle') == 1
        else:
            assert runtime.state['phase'] == 'canceled'
            assert service.started == 0 and 'prepare_vehicle' not in bridge.calls
        if outcome == 'operator_change':
            assert bridge.state['fcu']['mode'] == 'MANUAL'

    asyncio.run(scenario())


def test_overlapping_prepare_does_not_upgrade_location_request_to_arm():
    async def scenario():
        b=Bridge();b.state.update(ready=False,pose=None)
        r=Runtime(b,Manager(),Supervisor())
        await r.prepare(arm=False);task=r.task
        await asyncio.sleep(.01)
        await r.prepare()
        assert r.task is task and r.arm_requested is False
        b.state.update(ready=True,pose={'x':0.,'y':0.,'yaw':0.})
        await task
        assert r.state['phase']=='localized' and not b.state['fcu']['armed']
        assert 'prepare_vehicle' not in b.calls
    asyncio.run(scenario())


@pytest.mark.parametrize('recovers', [False, True])
def test_stalled_position_recovery_restarts_once_and_has_actionable_timeout(monkeypatch, recovers):
    import time
    from types import SimpleNamespace
    clock=[1.]
    monkeypatch.setattr('campus_mission.runtime.time', SimpleNamespace(
        monotonic=lambda:clock[0],time=time.time,time_ns=time.time_ns))
    async def no_wait(delay):clock[0]+=delay
    monkeypatch.setattr('campus_mission.runtime.asyncio.sleep',no_wait)
    async def scenario():
        b=Bridge();b.nodes=['/bt_navigator']
        b.state.update(ready=False,pose=None,pose_valid=False,localization_session_id='old',
                       reason='stop_latched: acknowledge_tracking_stop required after recovery',
                       external_navigation={'fresh':True,'ready':True})
        original=b.call
        async def call(op,**kwargs):
            if op=='acknowledge_tracking_stop':
                b.calls.append(op);return {'success':False,'message':'wait for verified position'}
            return await original(op,**kwargs)
        b.call=call
        class Service(Supervisor):
            current='active';starts=0
            async def status(self):return self.current
            async def stop(self):self.current='inactive'
            async def start(self):
                self.starts+=1;self.current='active'
                b.state.update(localization_session_id='new',reason='waiting_registration')
                if recovers:b.state.update(ready=True,pose_valid=True,pose={'x':0.,'y':0.,'yaw':0.})
        s=Service();r=Runtime(b,Manager(),s)
        await r.prepare(arm=False);await r.task
        assert s.starts==1 and 'prepare_vehicle' not in b.calls
        assert 30<=clock[0]<100
        if recovers:assert r.state['phase']=='localized'
        else:
            assert r.state['phase']=='failed' and '다시 준비' in r.snapshot()['message']
    asyncio.run(scenario())


@pytest.mark.parametrize('interrupt', ['cancel', 'operator'])
def test_position_recovery_can_be_interrupted_without_arming(monkeypatch, interrupt):
    async def scenario():
        b = Bridge(); b.nodes = ['/bt_navigator']
        b.state.update(ready=False, pose=None,
                       external_navigation={'fresh': True, 'fault_latched': True})
        entered = asyncio.Event(); hold = asyncio.Event(); original = b.call
        async def call(op, **args):
            if op == 'recover_externalnav':
                b.calls.append(op); entered.set(); await hold.wait()
                b.state['control_revision'] = 1
                return {'success': True}
            return await original(op, **args)
        b.call = call; r = Runtime(b, Manager(), Supervisor())
        await r.prepare(arm=False)
        await asyncio.wait_for(entered.wait(), 5)
        if interrupt == 'cancel':
            await r.cancel(); await r.cancel_task
        else:
            hold.set(); await r.task
        assert r.state['phase'] == 'canceled'
        assert 'prepare_vehicle' not in b.calls and 'navigate' not in b.calls
        assert not b.state['fcu']['armed']
    asyncio.run(scenario())


def test_tracking_restart_confirms_disarm_and_stops_before_starting(monkeypatch):
    async def no_wait(_):
        pass

    monkeypatch.setattr('campus_mission.runtime.asyncio.sleep', no_wait)

    async def scenario():
        b = Bridge()
        b.state['fcu']['armed'] = True
        b.state['stationary'] = False  # Broken VO cannot prove standstill.

        class Service(Supervisor):
            state = 'active'

            async def status(self):
                return self.state

            async def stop(self):
                assert not b.state['fcu']['armed']
                b.calls.append('stop_service')
                self.state = 'inactive'

            async def start(self):
                assert self.state == 'inactive'
                b.calls.append('start_service')

        r = Runtime(b, Manager(), Service())
        await r.restart_tracking()
        assert b.calls.index('disarm_vehicle') < b.calls.index('stop_service') < b.calls.index('start_service')
        assert 'prepare_vehicle' not in b.calls

    asyncio.run(scenario())


def test_tracking_restart_refuses_unconfirmed_disarm():
    async def scenario():
        b = Bridge()
        b.state['fcu']['armed'] = True
        original = b.call

        async def call(op, **args):
            if op == 'disarm_vehicle':
                return b.state['fcu']
            return await original(op, **args)

        b.call = call

        class Service(Supervisor):
            async def status(self):
                return 'active'

            async def stop(self):
                pytest.fail('must not stop while armed')

        with pytest.raises(RuntimeError, match='시동 해제가 확인되지'):
            await Runtime(b, Manager(), Service()).restart_tracking()

    asyncio.run(scenario())


def test_cold_start_waits_for_current_session_and_first_map_frame(monkeypatch):
    import time
    async def run():
        bridge = Bridge()
        bridge.state.update(ready=False, pose=None, localization_session_id='old',
                            reason='stop_latched: map correction jump; operator restart required')
        supervisor = Supervisor()
        runtime = Runtime(bridge, Manager(), supervisor)
        original = bridge.call
        now = [100.]
        samples = 0

        async def sleep(seconds):
            now[0] += seconds

        async def sample(op, **kwargs):
            nonlocal samples
            if op == 'status' and supervisor.started:
                samples += 1
                if samples == 3:
                    bridge.state.update(localization_session_id='new', reason='waiting_native_localization',
                                        external_navigation={'fresh':True,'reason':'need connected disarmed startup'})
                if samples >= 4:
                    bridge.state.update(waiting_first_map_frame=True,
                                        external_navigation={'fresh':True,'reason':'ready','ready':True})
                if now[0] >= 148:
                    bridge.state.update(ready=True, pose={'x':0.,'y':0.,'yaw':0.}, waiting_first_map_frame=False)
            return await original(op, **kwargs)

        from types import SimpleNamespace
        monkeypatch.setattr('campus_mission.runtime.time', SimpleNamespace(
            monotonic=lambda:now[0], time=time.time, time_ns=time.time_ns))
        monkeypatch.setattr('campus_mission.runtime.asyncio.sleep', sleep)
        bridge.call = sample
        await runtime.prepare(arm=False)
        await runtime.task
        assert runtime.state['phase'] == 'localized' and supervisor.started == 1
        assert 'prepare_vehicle' not in bridge.calls
    asyncio.run(run())


def test_restart_waits_for_new_session_instead_of_reusing_previous_restart_fault(monkeypatch):
    async def no_wait(_):pass
    monkeypatch.setattr('campus_mission.runtime.asyncio.sleep',no_wait)
    async def scenario():
        b=Bridge();b.state.update(ready=False,localization_session_id='old',
            reason='stop_latched: map correction jump; operator restart required')
        started=False;received=0;original=b.call
        async def call(op,**kwargs):
            nonlocal received
            if started and op=='status':
                received+=1
                if received>=4:
                    b.state.update(localization_session_id='new')
                if received>=6:
                    b.state.update(ready=True,reason='ready')
            return await original(op,**kwargs)
        b.call=call
        class Service(Supervisor):
            current='active'
            async def status(self):return self.current
            async def stop(self):self.current='inactive'
            async def start(self):
                nonlocal started
                started=True;self.current='active'
        r=Runtime(b,Manager(),Service())
        await r.prepare();await r.task
        assert received>=6 and r.state['phase']=='ready'
        assert b.calls.count('prepare_vehicle')==1
    asyncio.run(scenario())


@pytest.mark.parametrize('current',[True,False])
def test_health_reads_current_helper_failure_before_wrapper_exits(tmp_path,monkeypatch,current):
    import json,time
    from campus_mission.runtime import SystemdNavigation
    status_file=tmp_path/'process.json'
    began=time.time_ns()-2_000_000_000
    status_file.write_text(json.dumps({'invocation_id':'current','session':str(tmp_path),
        'start_time_ns':began,'state':'running','reason':''}))
    (tmp_path/'startup_failure.json').write_text(json.dumps({'status':'failed',
        'stage':'localization_memory','reason':'dictionary incomplete; full repair required',
        'time_ns':began+1 if current else began-1}))
    monkeypatch.setenv('CAMPUS_NAV_PROCESS_STATUS_FILE',str(status_file))
    async def scenario():
        service=SystemdNavigation()
        async def command(*args):return 0,'ActiveState=active\nInvocationID=current',''
        service.command=command
        health=await service.health()
        assert health['process']['state']==('failed' if current else 'running')
        if current:assert 'dictionary incomplete' in health['process']['reason']
    asyncio.run(scenario())


def test_boot_is_idle_prepare_is_explicit_and_repeat_is_idempotent():
    async def scenario():
        b, s = Bridge(), Supervisor()
        r = Runtime(b, Manager(), s)
        assert not b.calls and s.started == 0
        await r.prepare()
        first = r.task
        await r.prepare()
        assert r.task is first
        await r.task
        assert s.started == 1 and b.calls.count('prepare_vehicle') == 1
        assert r.state['phase'] == 'ready'
        await r.disarm()
        assert not b.state['fcu']['armed'] and r.state['phase'] == 'idle'
    asyncio.run(scenario())


@pytest.mark.parametrize('problem', ['map', 'ready', 'moving', 'sensor_duplicate', 'fcu_rejection'])
def test_failure_never_forces_arm_or_restarts_navigation(problem):
    async def scenario():
        b, s = Bridge(), Supervisor()
        r = Runtime(b, Manager(), s, wait_seconds=.01)
        if problem == 'map': b.state['map_match'] = False
        if problem == 'ready': b.state['ready'] = False
        if problem == 'moving': b.state['stationary'] = False
        if problem == 'sensor_duplicate': b.nodes = ['/camera/camera']
        if problem == 'fcu_rejection':
            original = b.call
            async def reject(op, **args):
                if op == 'prepare_vehicle': raise RuntimeError('FCU denied')
                return await original(op, **args)
            b.call = reject
        await r.prepare()
        await r.task
        assert r.state['phase'] == 'failed' and not b.state['fcu']['armed']
        assert s.started <= 1
        if problem == 'sensor_duplicate': assert s.started == 0
    asyncio.run(scenario())


def test_reuses_manual_navigation_and_rejects_active_goal():
    async def scenario():
        b, s, manager = Bridge(), Supervisor(), Manager()
        b.nodes = ['/bt_navigator', '/camera/camera']
        r = Runtime(b, manager, s)
        manager.active = {'id': 'mission'}
        with pytest.raises(ValueError): await r.prepare()
        manager.active = None
        await r.prepare()
        await r.task
        assert s.started == 0 and b.state['fcu']['armed']
    asyncio.run(scenario())


def test_shutdown_while_waiting_does_not_arm_or_resume():
    async def scenario():
        b = Bridge(); b.state['ready'] = False
        r = Runtime(b, Manager(), Supervisor())
        await r.prepare()
        await asyncio.sleep(.02)
        await r.close()
        assert not b.state['fcu']['armed'] and r.state['phase'] == 'canceled'
        restarted = Runtime(b, Manager(), Supervisor())
        assert restarted.task is None
    asyncio.run(scenario())


def test_cancel_waiting_and_retry_reuses_navigation_without_late_arm():
    async def scenario():
        b, supervisor = Bridge(), Supervisor()
        b.nodes = ['/bt_navigator']; b.state['ready'] = False
        r = Runtime(b, Manager(), supervisor)
        await r.prepare(); await asyncio.sleep(.02)
        request_id = r.request_id
        await r.cancel(); await r.cancel_task
        assert r.state['phase'] == 'canceled'
        assert 'prepare_vehicle' not in b.calls and supervisor.started == 0
        b.state['ready'] = True
        await r.prepare(); await r.task
        assert r.request_id != request_id and r.state['phase'] == 'ready'
        assert b.calls.count('prepare_vehicle') == 1 and supervisor.started == 0
    asyncio.run(scenario())


def test_latched_external_fault_is_visible_not_endless_wait():
    async def scenario():
        b = Bridge(); b.state['ready'] = False
        b.state['external_navigation'] = {'fresh': True, 'fault_latched': True,
            'automatic_recovery_pending': False, 'reason': 'odometry position discontinuity'}
        r = Runtime(b, Manager(), Supervisor(), wait_seconds=.01)
        await r.prepare(); await r.task
        assert r.state['phase'] == 'failed'
        assert 'disarm_vehicle' in b.calls and 'prepare_vehicle' not in b.calls
        assert any(c['id']=='vehicle' and c['ok'] for c in r.snapshot()['checks'])
        assert any(c['id']=='location' and not c['ok'] for c in r.snapshot()['checks'])
    asyncio.run(scenario())


def test_cancel_confirmation_failure_blocks_retry_until_acknowledged():
    async def scenario():
        b = Bridge(); b.state['ready'] = False
        original = b.call; fail = [True]
        async def call(op, **kwargs):
            if op == 'cancel_prepare_vehicle' and fail[0]: raise RuntimeError('worker unavailable')
            return await original(op, **kwargs)
        b.call = call
        r = Runtime(b, Manager(), Supervisor())
        await r.prepare(); await asyncio.sleep(.02)
        await r.cancel(); await r.cancel_task
        assert r.state['phase'] == 'cancel_failed'
        with pytest.raises(ValueError): await r.prepare()
        fail[0] = False
        await r.cancel(); await r.cancel_task
        assert r.state['phase'] == 'canceled'
    asyncio.run(scenario())


def test_immediate_cancel_before_task_runs_and_cancel_after_ready_are_safe():
    async def scenario():
        b = Bridge(); r = Runtime(b, Manager(), Supervisor())
        await r.prepare(); await r.cancel(); await r.cancel_task
        assert r.state['phase'] == 'canceled' and 'prepare_vehicle' not in b.calls
        await r.prepare(); await r.task
        before=list(b.calls)
        await r.cancel()
        assert b.calls == before and b.state['fcu']['armed']
    asyncio.run(scenario())


def test_explicit_failure_recovery_disarms_recovers_then_arms_without_goal():
    async def scenario():
        b=Bridge(); b.nodes=['/bt_navigator']
        b.state.update(ready=False,reason='stop_latched: acknowledge_tracking_stop required')
        b.state['fcu'].update(armed=True,mode='HOLD')
        b.state['external_navigation']={'fresh':True,'fault_latched':True,'reason':'odometry position discontinuity'}
        original=b.call
        async def call(op, **args):
            if op=='recover_externalnav':
                assert not b.state['fcu']['armed']
                b.calls.append(op); b.state['external_navigation'].update(fault_latched=False,ready=True)
                return {'success':True}
            if op=='acknowledge_tracking_stop':
                assert not b.state['fcu']['armed']
                b.calls.append(op);b.state.update(ready=True,reason='ready')
                return {'success':True}
            return await original(op,**args)
        b.call=call;supervisor=Supervisor();r=Runtime(b,Manager(),supervisor)
        await r.prepare(recover=True);await r.task
        assert r.state['phase']=='ready'
        ops=[x for x in b.calls if x in ['disarm_vehicle','recover_externalnav','acknowledge_tracking_stop','prepare_vehicle']]
        assert ops==['disarm_vehicle','recover_externalnav','acknowledge_tracking_stop','prepare_vehicle']
        assert supervisor.started==0 and 'navigate' not in b.calls
    asyncio.run(scenario())


def test_repeated_fault_after_recovery_fails_without_reset_loop():
    async def scenario():
        b=Bridge();b.state['ready']=False
        b.state['external_navigation']={'fresh':True,'fault_latched':True,'reason':'odometry position discontinuity'}
        original=b.call
        async def call(op,**args):
            if op=='recover_externalnav':b.calls.append(op);return {'success':True}
            return await original(op,**args)
        b.call=call;r=Runtime(b,Manager(),Supervisor())
        await r.prepare(recover=True);await r.task
        assert r.state['phase']=='failed' and b.calls.count('recover_externalnav')==1
        assert 'prepare_vehicle' not in b.calls
    asyncio.run(scenario())


@pytest.mark.parametrize('cause', ['startup', 'tracking_stop', 'fault'])
def test_plain_prepare_selects_recovery_from_fresh_server_state(cause):
    async def scenario():
        b=Bridge();b.nodes=['/bt_navigator'];b.state.update(ready=False,stationary=False)
        b.state['fcu'].update(armed=True,mode='HOLD')
        if cause=='startup':
            b.state['external_navigation']={'fresh':True,'reason':'need connected disarmed startup'}
        elif cause=='tracking_stop':
            b.state['reason']='stop_latched: acknowledge_tracking_stop required after recovery'
        else:
            b.state['external_navigation']={'fresh':True,'fault_latched':True,'automatic_recovery_pending':False}
        original=b.call
        async def call(op,**args):
            result=await original(op,**args)
            if op=='disarm_vehicle':
                b.state.update(ready=True,stationary=True,reason='ready',external_navigation={'fresh':True,'ready':True})
            return result
        b.call=call;r=Runtime(b,Manager(),Supervisor())
        await r.prepare();await r.task
        assert r.state['phase']=='ready'
        assert b.calls.index('disarm_vehicle')<b.calls.index('prepare_vehicle')
        assert b.calls.count('disarm_vehicle')==1 and 'navigate' not in b.calls
    asyncio.run(scenario())


def test_already_prepared_request_is_noop_even_when_stationary_noise_returns():
    async def scenario():
        b=Bridge();s=Supervisor();r=Runtime(b,Manager(),s)
        b.state.update(stationary=False)
        b.state['fcu'].update(armed=True,mode='GUIDED')
        for _ in range(2):
            result=await r.prepare()
            assert result['phase']=='ready' and r.task is None
        assert b.calls==['status','status'] and s.started==0
        # A later real disarm makes the same button perform preparation again.
        b.state.update(stationary=True)
        b.state['fcu'].update(armed=False,mode='MANUAL')
        await r.prepare();await r.task
        assert b.calls.count('prepare_vehicle')==1
    asyncio.run(scenario())


def test_arm_failure_cancels_old_request_then_retries_without_launch_restart():
    async def scenario():
        b=Bridge();b.nodes=['/bt_navigator'];original=b.call;arms=[];cancels=[]
        async def call(op,**args):
            if op=='prepare_vehicle':
                arms.append(args['request_id'])
                if len(arms)==1:raise RuntimeError('GUIDED response timeout')
            if op=='cancel_prepare_vehicle':cancels.append(args['request_id'])
            return await original(op,**args)
        b.call=call;s=Supervisor();r=Runtime(b,Manager(),s)
        await r.prepare();await r.task
        assert r.state['phase']=='ready' and len(arms)==2 and arms[0]!=arms[1]
        assert cancels==[arms[0]] and s.started==0
    asyncio.run(scenario())


def test_cancel_during_automatic_retry_never_arms_later():
    async def scenario():
        b=Bridge();b.nodes=['/bt_navigator'];original=b.call;failed=asyncio.Event();arms=[]
        async def call(op,**args):
            if op=='prepare_vehicle':
                arms.append(args['request_id']);failed.set();raise RuntimeError('temporary failure')
            return await original(op,**args)
        b.call=call;r=Runtime(b,Manager(),Supervisor())
        await r.prepare();await failed.wait();await asyncio.sleep(.05)
        await r.cancel();await r.cancel_task;await asyncio.sleep(.05)
        assert r.state['phase']=='canceled' and len(arms)==1 and not b.state['fcu']['armed']
    asyncio.run(scenario())


def test_retry_requires_acknowledged_cancellation():
    async def scenario():
        b=Bridge();b.nodes=['/bt_navigator'];original=b.call;arms=[]
        async def call(op,**args):
            if op=='prepare_vehicle':arms.append(op);raise RuntimeError('timeout')
            if op=='cancel_prepare_vehicle':raise RuntimeError('cancel unavailable')
            return await original(op,**args)
        b.call=call;r=Runtime(b,Manager(),Supervisor())
        await r.prepare();await r.task
        assert r.state['phase']=='cancel_failed' and len(arms)==1
    asyncio.run(scenario())


@pytest.mark.parametrize('persistent', [False, True])
def test_visual_yaw_convergence_keeps_one_bounded_cancellable_preparation(monkeypatch, persistent):
    async def run():
        b = Bridge(); b.nodes = ['/bt_navigator']; original = b.call
        b.state.update(prearm_reason='PreArm: VisOdom: yaw diff 17.7 deg', prearm_age=0.)
        attempts=[]; canceled=[]
        async def call(op, **kw):
            if op == 'prepare_vehicle':
                attempts.append(kw['request_id'])
                if persistent or len(attempts) < 5:
                    raise RuntimeError('FCU가 시동 요청을 거절했습니다 (result=4).')
            if op == 'cancel_prepare_vehicle': canceled.append(kw['request_id'])
            return await original(op, **kw)
        async def no_wait(_): pass
        monkeypatch.setattr('campus_mission.runtime.asyncio.sleep', no_wait)
        b.call=call; r=Runtime(b,Manager(),Supervisor())
        await r.prepare(); task=r.task; await task
        assert r.task is task
        assert len(attempts) == (12 if persistent else 5)
        assert canceled == (attempts if persistent else attempts[:-1])
        assert r.state['phase'] == ('failed' if persistent else 'ready')
        assert b.state['fcu']['armed'] is (not persistent)
    asyncio.run(run())


def test_recovery_waits_for_connection_before_disarm(monkeypatch):
    async def run():
        b=Bridge(); b.state['fcu']['connected']=False; original=b.call; count=0
        async def call(op, **kw):
            nonlocal count
            if op=='status':
                count+=1
                if count>=4:b.state['fcu']['connected']=True
            if op=='disarm_vehicle':assert b.state['fcu']['connected']
            return await original(op, **kw)
        async def no_wait(_):pass
        monkeypatch.setattr('campus_mission.runtime.asyncio.sleep', no_wait)
        b.call=call; r=Runtime(b,Manager(),Supervisor())
        await r.prepare(recover=True); await r.task
        assert r.state['phase']=='ready' and b.calls.count('disarm_vehicle')==1
    asyncio.run(run())


def test_prearm_retry_requires_fresh_specific_reason():
    from campus_mission.runtime import transient_prearm, preparation_failure
    assert transient_prearm({'prearm_reason':'PreArm: VisOdom: yaw diff 12 deg','prearm_age':1})
    assert not transient_prearm({'prearm_reason':'PreArm: VisOdom: yaw diff 12 deg','prearm_age':11})
    assert not transient_prearm({'prearm_reason':'PreArm: Battery low','prearm_age':1})
    assert '멈춰' not in preparation_failure('FCU가 시동 요청을 거절했습니다')


def test_transient_inventory_failure_retries_only_inventory():
    async def scenario():
        b=Bridge();b.nodes=['/bt_navigator'];original=b.call;attempts=[]
        async def call(op,**args):
            if op=='runtime':
                attempts.append(op)
                if len(attempts)==1:raise RuntimeError('worker busy')
            return await original(op,**args)
        b.call=call;s=Supervisor();r=Runtime(b,Manager(),s)
        await r.prepare();await r.task
        assert r.state['phase']=='ready' and len(attempts)==2 and s.started==0
    asyncio.run(scenario())


def test_persistent_arm_rejection_stops_after_three_cleaned_attempts():
    async def scenario():
        b=Bridge();b.nodes=['/bt_navigator'];original=b.call;arms=[];cancels=[]
        async def call(op,**args):
            if op=='prepare_vehicle':arms.append(args['request_id']);raise RuntimeError('FCU denied')
            if op=='cancel_prepare_vehicle':cancels.append(args['request_id'])
            return await original(op,**args)
        b.call=call;r=Runtime(b,Manager(),Supervisor())
        await r.prepare();await r.task
        assert r.state['phase']=='failed' and len(set(arms))==3
        assert cancels==arms and not b.state['fcu']['armed']
    asyncio.run(scenario())


@pytest.mark.parametrize('stage', ['waiting', 'arming'])
def test_external_vehicle_change_stops_preparation_without_undo_or_retry(stage):
    from campus_mission.vehicle_authority import OVERRIDE
    async def scenario():
        b = Bridge()
        original = b.call
        status_calls = 0
        async def manual_change(op, **args):
            nonlocal status_calls
            if op == 'status':
                status_calls += 1
                if stage == 'waiting' and status_calls == 2:
                    b.state['control_revision'] = 1
                    b.state['fcu'].update(armed=True, mode='MANUAL')
            if op == 'prepare_vehicle' and stage == 'arming':
                b.calls.append(op)
                b.state['control_revision'] = 1
                b.state['fcu'].update(armed=False, mode='MANUAL')
                raise RuntimeError(OVERRIDE)
            return await original(op, **args)
        b.call = manual_change
        r = Runtime(b, Manager(), Supervisor())
        await r.prepare(); await r.task
        assert r.state['phase'] == 'canceled'
        assert b.state['fcu']['mode'] == 'MANUAL'
        assert 'cancel_prepare_vehicle' not in b.calls
        assert 'disarm_vehicle' not in b.calls
        assert b.calls.count('prepare_vehicle') == (stage == 'arming')
        b.call = original  # Only a NEW user request can prepare again.
        await r.prepare(); await r.task
        assert r.state['phase'] == 'ready'
    asyncio.run(scenario())


@pytest.mark.parametrize('invocation', ['current', 'old', ''])
def test_service_health_reads_only_the_current_systemd_invocation(tmp_path, monkeypatch, invocation):
    import json
    from campus_mission.runtime import SystemdNavigation
    path = tmp_path/'process.json'
    path.write_text(json.dumps({'schema': 1, 'invocation_id': invocation,
                                'state': 'failed', 'reason': 'old failure'}))
    monkeypatch.setenv('CAMPUS_NAV_PROCESS_STATUS_FILE', str(path))

    async def scenario():
        service = SystemdNavigation()
        async def command(*args):
            assert args[0] == 'show'
            current = 'current' if invocation else ''
            return 0, 'ActiveState=active\nInvocationID='+current, ''
        service.command = command
        status = await service.health()
        assert ('process' in status) == (invocation == 'current')
    asyncio.run(scenario())


@pytest.mark.parametrize('arm', [False, True])
def test_current_startup_failure_ends_the_same_preparation_without_arm(arm):
    import time
    async def scenario():
        b = Bridge()
        class Service(Supervisor):
            async def health(self):
                return {'ActiveState': 'active', 'process': {
                    'start_time_ns': time.time_ns(), 'state': 'failed',
                    'reason': 'localization_memory: dictionary incomplete; full repair required'}}
        service = Service()
        # The stale ready telemetry is deliberately tempting: process health wins.
        b.state.update(ready=arm)
        if not arm:
            b.state['pose'] = None
        r = Runtime(b, Manager(), service)
        await r.prepare(arm=arm)
        await r.task
        assert r.state['phase'] == 'failed'
        assert '특징 사전 복구' in r.snapshot()['message']
        assert 'dictionary incomplete' in r.state['message']
        assert service.started == 1 and 'prepare_vehicle' not in b.calls
        assert set(b.calls) <= {'status', 'runtime'}
    asyncio.run(scenario())


def test_launch_exit_zero_is_failure_when_it_disappears_during_preparation(monkeypatch):
    async def scenario():
        b = Bridge(); b.state['ready'] = False
        class Service(Supervisor):
            samples = iter(['active', 'inactive'])
            async def health(self):
                return {'ActiveState': next(self.samples), 'Result': 'success', 'ExecMainStatus': '0'}
        async def no_wait(_): pass
        monkeypatch.setattr('campus_mission.runtime.asyncio.sleep', no_wait)
        r = Runtime(b, Manager(), Service())
        await r.prepare(); await r.task
        assert r.state['phase'] == 'failed'
        assert '종료' in r.snapshot()['message']
        assert 'prepare_vehicle' not in b.calls
    asyncio.run(scenario())


@pytest.mark.parametrize('event,revision', [('disconnected', 1), ('mode', 1), ('armed', 1), ('disconnected', 2)])
def test_confirmed_startup_failure_explains_disconnect_but_preserves_operator_override(event, revision):
    import time
    async def scenario():
        b = Bridge()
        class Service(Supervisor):
            async def health(self):
                b.state.update(control_revision=revision,
                               control_event={'reason': event, 'revision': revision})
                return {'ActiveState': 'failed', 'process': {
                    'start_time_ns': time.time_ns(), 'state': 'failed',
                    'reason': 'localization_memory: dictionary incomplete; full repair required'}}
        r = Runtime(b, Manager(), Service())
        await r.prepare(); await r.task
        expected = 'failed' if (event, revision) == ('disconnected', 1) else 'canceled'
        assert r.state['phase'] == expected
        assert 'prepare_vehicle' not in b.calls and 'disarm_vehicle' not in b.calls
        assert 'cancel_prepare_vehicle' not in b.calls
    asyncio.run(scenario())


def test_inactive_start_acceptance_is_bounded_and_ignores_old_failure(monkeypatch):
    import time
    async def scenario():
        b = Bridge(); b.state['ready'] = False
        waits = []
        clock = [100.]
        monkeypatch.setattr('campus_mission.runtime.time.monotonic', lambda: clock[0])
        class Service(Supervisor):
            async def health(self):
                return {'ActiveState': 'inactive', 'process': {
                    'start_time_ns': time.time_ns()-10_000_000_000,
                    'state': 'failed', 'reason': 'old failure'}}
        async def no_wait(seconds):
            waits.append(seconds); clock[0] += seconds
        monkeypatch.setattr('campus_mission.runtime.asyncio.sleep', no_wait)
        r = Runtime(b, Manager(), Service())
        await r.prepare(); await r.task
        assert r.state['phase'] == 'failed' and len(waits) == 5
        assert 'old failure' not in r.snapshot()['message']
        assert 'prepare_vehicle' not in b.calls
    asyncio.run(scenario())


def test_failure_report_arriving_after_disconnect_still_explains_failed_startup():
    import time
    async def scenario():
        b = Bridge()
        class Service(Supervisor):
            checks = 0
            async def health(self):
                self.checks += 1
                b.state.update(control_revision=1,
                               control_event={'reason': 'disconnected', 'revision': 1})
                if self.checks == 1:
                    return {'ActiveState': 'active'}
                return {'ActiveState': 'failed', 'process': {
                    'start_time_ns': time.time_ns(), 'state': 'failed',
                    'reason': 'localization_memory: dictionary incomplete; full repair required'}}
        r = Runtime(b, Manager(), Service())
        await r.prepare(); await r.task
        assert r.state['phase'] == 'failed'
        assert '특징 사전 복구' in r.snapshot()['message']
        assert 'prepare_vehicle' not in b.calls
    asyncio.run(scenario())


def test_manual_navigation_does_not_inherit_a_stopped_service_failure():
    async def scenario():
        b = Bridge(); b.nodes = ['/bt_navigator']
        class Service(Supervisor):
            async def health(self):
                pytest.fail('manual launch must not inherit old service health')
        r = Runtime(b, Manager(), Service())
        await r.prepare(); await r.task
        assert r.state['phase'] == 'ready'
        assert r.supervisor.started == 0
    asyncio.run(scenario())


@pytest.mark.parametrize('mismatch', [None, 'pid', 'boot_id', 'before_start', 'old_start'])
def test_inactive_service_keeps_cause_only_for_same_last_process(tmp_path, monkeypatch, mismatch):
    import json
    from pathlib import Path
    from campus_mission.runtime import SystemdNavigation
    process = {'schema': 1, 'invocation_id': 'finished', 'pid': 1234,
               'boot_id': Path('/proc/sys/kernel/random/boot_id').read_text().strip(),
               'start_monotonic_ns': 11_000_000_000,
               'state': 'failed', 'reason': 'dictionary incomplete'}
    if mismatch == 'pid': process['pid'] = 5678
    if mismatch == 'boot_id': process['boot_id'] = 'previous boot'
    if mismatch == 'before_start': process['start_monotonic_ns'] = 9_000_000_000
    if mismatch == 'old_start': process['start_monotonic_ns'] = 41_000_000_000
    path = tmp_path/'process.json'; path.write_text(json.dumps(process))
    monkeypatch.setenv('CAMPUS_NAV_PROCESS_STATUS_FILE', str(path))
    async def scenario():
        service = SystemdNavigation()
        async def command(*args):
            return 0, ('ActiveState=failed\nInvocationID=\nExecMainPID=1234\n'
                       'ExecMainStartTimestampMonotonic=10000000'), ''
        service.command = command
        status = await service.health()
        assert ('process' in status) == (mismatch is None)
    asyncio.run(scenario())


@pytest.mark.parametrize('manual_change', [False, True])
def test_replacing_navigation_process_cannot_reuse_pending_preparation(manual_change):
    import time
    async def scenario():
        b = Bridge(); b.state['ready'] = False
        class Service(Supervisor):
            samples = iter(['original', 'replacement'])
            async def health(self):
                invocation = next(self.samples)
                if invocation == 'replacement':
                    b.state['ready'] = True
                    if manual_change:
                        b.state.update(control_revision=1,
                                       control_event={'reason': 'mode', 'revision': 1})
                        b.state['fcu']['mode'] = 'MANUAL'
                return {'ActiveState': 'active', 'InvocationID': invocation, 'process': {
                    'invocation_id': invocation, 'state': 'running',
                    'start_time_ns': time.time_ns()}}
        r = Runtime(b, Manager(), Service())
        await r.prepare(); await r.task
        assert r.state['phase'] == 'canceled'
        assert 'prepare_vehicle' not in b.calls and 'disarm_vehicle' not in b.calls
    asyncio.run(scenario())


def test_new_start_does_not_pin_the_previous_invocation_report():
    import time
    async def scenario():
        b = Bridge(); b.state['ready'] = False
        class Service(Supervisor):
            samples = iter(['old', 'current'])
            async def health(self):
                invocation = next(self.samples)
                if invocation == 'current': b.state['ready'] = True
                return {'ActiveState': 'active', 'InvocationID': invocation, 'process': {
                    'invocation_id': invocation, 'state': 'running',
                    'start_time_ns': time.time_ns() - (10_000_000_000 if invocation == 'old' else 0)}}
        r = Runtime(b, Manager(), Service())
        await r.prepare(); await r.task
        assert r.state['phase'] == 'ready'
        assert r.navigation_invocation_id == 'current'
        assert b.calls.count('prepare_vehicle') == 1
    asyncio.run(scenario())
