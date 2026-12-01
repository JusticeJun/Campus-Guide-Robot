import asyncio
from types import SimpleNamespace

import pytest

from campus_mission import local_ai
from campus_mission.ai import AI
from campus_mission.offline_lock import discovery_lock


@pytest.mark.parametrize('queued', [False, True])
def test_denied_model_request_never_releases_offline_runner(monkeypatch, queued):
    async def run():
        ai = AI()
        ai.provider = 'ollama'
        def forbidden(*args, **kwargs):
            pytest.fail('Offline discovery owns the model: no navigation change, inference or cleanup allowed')
        ai.resources = SimpleNamespace(inference_active=False, suspend_navigation=forbidden, release=forbidden)
        monkeypatch.setattr(local_ai, 'evict_models', forbidden)
        monkeypatch.setattr(local_ai, 'local_request', forbidden)
        if queued:
            await ai.local_lock.acquire()
            task = asyncio.create_task(ai.request({'model': ai.vlm}))
            await asyncio.sleep(0)
        with discovery_lock():
            if queued:
                ai.local_lock.release()
            else:
                task = asyncio.create_task(ai.request({'model': ai.vlm}))
            with pytest.raises(ValueError, match='오프라인'):
                await task
        assert not ai.resources.inference_active and not ai.local_lock.locked()
    asyncio.run(run())


@pytest.mark.parametrize('outcome', ['success', 'cancel', 'failed'])
def test_interlock_holds_until_vision_runner_is_released(monkeypatch, outcome):
    async def run():
        ai = AI()
        ai.provider = 'ollama'
        entered = asyncio.Event()
        releasing = asyncio.Event()
        allow_release = asyncio.Event()
        def offline_blocked():
            with pytest.raises(ValueError, match='로컬 GPU'):
                with discovery_lock():
                    pytest.fail('An offline operation acquired an active model')
        async def suspend():
            assert ai.resources.inference_active and ai.local_lock.locked()
            offline_blocked()
        async def response(*args, **kwargs):
            assert not kwargs['keep_warm']
            entered.set()
            if outcome == 'cancel':
                await asyncio.Future()
            if outcome == 'failed':
                raise RuntimeError('model failed')
            return {'output': []}
        async def release():
            releasing.set()
            assert ai.resources.inference_active and ai.local_lock.locked()
            offline_blocked()
            await allow_release.wait()
        ai.resources = SimpleNamespace(inference_active=False, suspend_navigation=suspend, release=release)
        monkeypatch.setattr(local_ai, 'local_request', response)
        task = asyncio.create_task(ai.request({'model': ai.vlm}))
        await asyncio.wait_for(entered.wait(), 1)
        if outcome == 'cancel':
            task.cancel()
        await asyncio.wait_for(releasing.wait(), 1)
        if outcome == 'cancel':
            task.cancel()
        waiter = asyncio.create_task(ai.local_lock.acquire())
        await asyncio.sleep(0)
        assert not waiter.done() and not task.done() and ai.resources.inference_active
        offline_blocked()
        allow_release.set()
        if outcome == 'success':
            assert await task == {'output': []}
        else:
            with pytest.raises(asyncio.CancelledError if outcome == 'cancel' else RuntimeError):
                await task
        await asyncio.wait_for(waiter, 1)
        ai.local_lock.release()
        assert not ai.resources.inference_active
        with discovery_lock():
            pass
    asyncio.run(run())


@pytest.mark.parametrize('next_state', ['inactive', 'activating'])
def test_chat_waits_for_existing_navigation_shutdown(next_state):
    from campus_mission.edge_resources import EdgeResources, NavigationTransitionError

    async def scenario():
        calls = []

        async def call(op, **kwargs):
            calls.append(op)
            if op == 'runtime':
                return {'nodes': []}
            assert op == 'status'
            return {'fcu': {'connected': True, 'armed': False}}

        bridge = SimpleNamespace(call=call)
        states = iter(['deactivating', 'deactivating', next_state])

        async def status():
            return next(states)

        edge = EdgeResources(bridge, SimpleNamespace(supervisor=SimpleNamespace(status=status)),
                             None)
        if next_state == 'inactive':
            await edge.suspend_navigation()
            assert edge.phase == 'inference'
            assert calls == ['status', 'runtime']
        else:
            with pytest.raises(NavigationTransitionError, match='새 주행 준비'):
                await edge.suspend_navigation()
            assert calls == ['status']

    asyncio.run(scenario())


def test_model_handoff_waits_for_delayed_dds_departure(monkeypatch):
    from campus_mission.edge_resources import EdgeResources

    async def run():
        observations=iter([['/rtabmap']]*5+[[]])
        waits=[]
        async def call(op, **kwargs):
            if op=='runtime':
                return {'nodes':next(observations)}
            return {'fcu':{'connected':True,'armed':False}}
        async def status():return 'inactive'
        async def sleep(delay):waits.append(delay)
        monkeypatch.setattr(asyncio,'sleep',sleep)
        edge=EdgeResources(SimpleNamespace(call=call),SimpleNamespace(supervisor=SimpleNamespace(status=status)),None)
        async def ready(callback):pass
        edge.thermal.wait_ready=ready
        await edge.suspend_navigation()
        assert len(waits)==5 and edge.phase=='inference'
    asyncio.run(run())
