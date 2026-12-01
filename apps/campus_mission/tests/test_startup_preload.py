import asyncio
from types import SimpleNamespace

import pytest

from campus_mission.app import create_app
from campus_mission.edge_resources import EdgeResources
from campus_mission.offline_lock import discovery_lock, ensure_no_discovery
from campus_mission.thermal import ThermalGuard
from test_mission import config, catalog, FakeBridge


class Supervisor:
    def __init__(self):
        self.unit = 'inactive'

    async def status(self):
        return self.unit


class Bridge(FakeBridge):
    def __init__(self):
        super().__init__()
        self.nodes = ['/campus_mission_bridge']

    async def call(self, op, **kwargs):
        if op == 'runtime':
            self.calls.append((op, kwargs))
            return {'nodes': self.nodes}
        return await super().call(op, **kwargs)


def resources(config):
    bridge = Bridge()
    runtime = SimpleNamespace(state={'phase': 'idle'}, supervisor=Supervisor())
    edge = EdgeResources(bridge, runtime, catalog(config))
    edge.thermal = ThermalGuard(enabled=False)
    ai = SimpleNamespace(provider='ollama', llm='fake-installed-model',
                         local_lock=asyncio.Lock(), enabled=True)
    return edge, ai, bridge, runtime


@pytest.fixture
def calls(monkeypatch):
    events = []
    monkeypatch.setenv('CAMPUS_EVALUATION_LOG', 'false')
    monkeypatch.setattr('campus_mission.edge_resources.ThermalGuard',
                        lambda: ThermalGuard(enabled=False))

    def no_rpc(*args, **kwargs):
        raise AssertionError('Startup unit tests must not call the live model server')

    async def preload(model, thermal=None):
        events.append(('load', model))

    async def evict():
        events.append(('evict',))

    monkeypatch.setattr('campus_mission.local_ai.preload_model', preload, raising=False)
    monkeypatch.setattr('campus_mission.local_ai.evict_models', evict)
    monkeypatch.setattr('campus_mission.local_ai.rpc', no_rpc)
    return events


@pytest.mark.parametrize('fcu', [None, {'connected': True, 'armed': False}])
def test_preload_only_reads_vehicle_state_and_keeps_unobserved_fcu_explicit(config, calls, fcu):
    async def scenario():
        edge, ai, bridge, runtime = resources(config)
        bridge.state['fcu'] = fcu
        edge.start_preload(ai, lambda: True)
        await edge.preload_task
        assert calls == [('load', ai.llm)]
        assert {op for op, _ in bridge.calls} == {'status', 'runtime'}
        assert runtime.supervisor.unit == 'inactive'
        assert edge.snapshot()['warmup_error'] is None
        assert edge.warmup_reason.endswith('fcu_disarmed' if fcu else 'fcu_unobserved')
        assert not edge.inference_active

    asyncio.run(scenario())


@pytest.mark.parametrize('blocked', ['navigation', 'preparation', 'request', 'armed',
                                    'fcu_unknown', 'external_goal', 'mavros', 'mapping'])
def test_preload_skips_active_vehicle_mapping_or_requests_without_stopping_them(config, calls, blocked):
    async def scenario():
        edge, ai, bridge, runtime = resources(config)
        idle = lambda: blocked != 'request'
        if blocked == 'navigation':
            runtime.supervisor.unit = 'active'
        elif blocked == 'preparation':
            runtime.state['phase'] = 'starting'
        elif blocked in ('armed', 'fcu_unknown'):
            bridge.state['fcu'] = {'connected': True, 'armed': True if blocked == 'armed' else None}
        elif blocked == 'external_goal':
            bridge.state['external_goal'] = True
        elif blocked in ('mavros', 'mapping'):
            bridge.nodes.append('/other/mavros' if blocked == 'mavros' else '/mapping/rtabmap')
        edge.start_preload(ai, idle)
        await edge.preload_task
        assert not calls
        assert {op for op, _ in bridge.calls} <= {'status', 'runtime'}
        assert edge.warmup_reason
        assert not edge.inference_active

    asyncio.run(scenario())


def test_offline_discovery_prevents_background_preload(config, calls):
    async def scenario():
        edge, ai, _, _ = resources(config)
        with discovery_lock():
            edge.start_preload(ai, lambda: True)
            await edge.preload_task
        assert not calls
        assert edge.warmup_reason == 'offline_discovery_running'

    asyncio.run(scenario())


def test_normal_request_waits_for_preload_and_discovery_stays_excluded(config, calls, monkeypatch):
    async def scenario():
        edge, ai, _, _ = resources(config)
        entered, finish = asyncio.Event(), asyncio.Event()

        async def preload(model, thermal=None):
            assert ai.local_lock.locked() and edge.inference_active
            entered.set()
            await finish.wait()

        monkeypatch.setattr('campus_mission.local_ai.preload_model', preload)
        edge.start_preload(ai, lambda: True)
        await entered.wait()
        ensure_no_discovery()  # A foreground request is admitted to its local-lock queue.
        with pytest.raises(ValueError):
            with discovery_lock():
                pass
        acquired = asyncio.Event()

        async def request():
            async with ai.local_lock:
                acquired.set()

        request_task = asyncio.create_task(request())
        await asyncio.sleep(0)
        assert not acquired.is_set()
        finish.set()
        await edge.preload_task
        await request_task
        assert acquired.is_set()
        with discovery_lock():
            pass
        assert not calls  # No eviction of a successful warm model.

    asyncio.run(scenario())


def test_release_waits_for_preload_cancellation_cleanup_before_eviction(config, calls, monkeypatch):
    async def scenario():
        edge, ai, _, _ = resources(config)
        entered, cleaning, finish = asyncio.Event(), asyncio.Event(), asyncio.Event()

        async def preload(model, thermal=None):
            entered.set()
            try:
                await asyncio.Event().wait()
            finally:
                cleaning.set()
                await finish.wait()

        monkeypatch.setattr('campus_mission.local_ai.preload_model', preload)
        edge.start_preload(ai, lambda: True)
        await entered.wait()
        released = asyncio.create_task(edge.release())
        await cleaning.wait()
        assert not released.done() and not calls
        assert ai.local_lock.locked() and edge.inference_active
        finish.set()
        await released
        assert calls == [('evict',)]
        assert not ai.local_lock.locked() and not edge.inference_active

    asyncio.run(scenario())


def test_canceling_queued_preload_does_not_clear_foreground_inference(config, calls):
    async def scenario():
        edge, ai, _, _ = resources(config)
        async with ai.local_lock:
            edge.inference_active = True
            edge.phase = 'inference'
            edge.start_preload(ai, lambda: True)
            await asyncio.sleep(0)
            await edge.cancel_preload()
            assert edge.inference_active and edge.phase == 'inference'
        assert not calls

    asyncio.run(scenario())


def test_failed_warmup_is_visible_without_crashing_web_startup(config, calls, monkeypatch):
    async def scenario():
        edge, ai, _, _ = resources(config)

        async def failure(model, thermal=None):
            raise RuntimeError('model allocation failed')

        monkeypatch.setattr('campus_mission.local_ai.preload_model', failure)
        edge.start_preload(ai, lambda: True)
        await edge.preload_task
        assert edge.snapshot()['warmup_error'] == 'model allocation failed'
        assert not edge.inference_active

    asyncio.run(scenario())


def test_web_lifespan_preload_is_background_and_shutdown_releases_it(config, calls, monkeypatch):
    async def scenario():
        config['service_controls'] = True
        bridge = Bridge()
        entered = asyncio.Event()
        stopped = []
        runtime = SimpleNamespace(state={'phase': 'idle'}, supervisor=Supervisor())

        async def close():
            stopped.append('runtime')

        runtime.close = close
        monkeypatch.setattr('campus_mission.app.Runtime', lambda *_: runtime)
        async def close_manager():
            stopped.append('manager')

        async def close_conversation():
            stopped.append('conversation')

        manager = SimpleNamespace(active=None, close=close_manager)
        conversation = SimpleNamespace(busy=False, close=close_conversation)
        monkeypatch.setattr('campus_mission.app.Manager', lambda *_: manager)
        monkeypatch.setattr('campus_mission.app.Conversation', lambda *_: conversation)
        ai = SimpleNamespace(provider='ollama', llm='fake-installed-model',
                             local_lock=asyncio.Lock(), enabled=True)

        async def preload(model, thermal=None):
            entered.set()
            await asyncio.Event().wait()

        monkeypatch.setattr('campus_mission.local_ai.preload_model', preload)
        app = create_app(config, bridge=bridge, ai=ai)
        async with app.router.lifespan_context(app):
            try:
                await asyncio.wait_for(entered.wait(), 2)
            except asyncio.TimeoutError:
                pytest.fail(str(app.state.edge.snapshot()))
            assert app.state.edge.snapshot()['preloading']
            assert not app.state.edge.preload_task.done()
        assert calls == [('evict',)]
        assert stopped == ['conversation', 'runtime', 'manager']
        assert app.state.edge.preload_task.done()

    asyncio.run(scenario())
