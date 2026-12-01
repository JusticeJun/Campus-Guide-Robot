"""Replay the reported entrance request and its explicit map corrections, without inference."""
import asyncio

import pytest

from campus_mission.catalog import Place, Pose
from campus_mission.conversation import Conversation
from campus_mission.manager import Manager
from test_map_reasoning import setup_manager
from test_mission import FakeAI, FakeBridge, catalog, config
from test_semantic import calibrated


class ModelAI(FakeAI):
    model_dialogue = True

    def __init__(self, task, objective, reply):
        self.answer = dict(task=task, place_id='gate', category='', nearest=False,
                           question=objective, reply=reply)
        self.calls = 0

    async def interpret(self, *args, **kwargs):
        self.calls += 1
        return dict(self.answer)


def entrance_service(config, task='inspect', objective='청운관 정문 주변 사람 수 확인'):
    cat = calibrated(catalog(config))
    cat.save(Place(id='gate', name='청운관', note='정문', aliases=['청운관 정문'],
                   category='building_entrance', observation_pose=Pose(x=-1., y=1., yaw=.4)))
    ai = ModelAI(task, objective, '청운관 정문 쪽을 살펴볼게요. 지도에 표시한 도착점이 맞나요?')
    manager = Manager(cat, FakeBridge(), ai, config['data_dir'])
    return Conversation(manager, None, ai), manager


@pytest.mark.parametrize('task', ['inspect', 'photograph'])
def test_registered_entrance_proposal_and_direct_alternative_preserve_task_and_new_xy(config, task):
    async def run():
        chat, manager = entrance_service(config, task)
        text = ('지금 청운관 정문쪽에 사람이 많은지 확인하고싶어' if task == 'inspect'
                else '청운관 정문 쪽 사진 한 장 찍어줘')
        await chat.submit(text, 'original', 'thread'); await chat.task
        initial = chat.preview('thread')
        assert initial['approval'] == 'destination_pending'
        assert initial['plan']['stops'][0]['pose'] == {'x': -1., 'y': 1., 'yaw': .4}
        assert initial['plan']['source'] == 'registered_place'
        assert chat.history('thread')[-1]['role'] == 'assistant'
        assert chat.history('thread')[-1]['text'] == manager.ai.answer['reply']
        ctx = chat.map_context('thread')
        assert ctx['source_text'] == text
        point = dict(x=.5, y=-.5, map_fingerprint=manager.catalog.fingerprint, context_id=ctx['id'])
        await chat.submit('지도에 표시한 지점에 도착하도록 이어서 계획해 줘', 'alternative', 'thread', map_target=point)
        await chat.task
        revised = chat.preview('thread')
        assert revised['approval'] == 'destination_pending'
        assert revised['decision']['task'] == task
        assert revised['plan']['user_destination'] == {'x': .5, 'y': -.5}
        assert revised['plan']['stops'][0]['pose']['x'] == .5
        assert revised['plan']['stops'][0]['pose']['y'] == -.5
        assert ctx['question'] in revised['decision']['question']
        assert revised['decision']['source_text'] == text
        assert chat.map_context('thread')['source_text'] == text
        if task == 'photograph':
            assert revised['plan']['photo_count'] == 1
        assert manager.ai.calls == 1
        assert not manager.history() and not manager.bridge.calls
        with pytest.raises(ValueError):
            await chat.execute_plan('thread', 'original')
        await chat.close(); await manager.close()
    asyncio.run(run())


def test_inferred_entrance_offer_allows_direct_point_without_selecting_an_old_candidate(config):
    async def run():
        manager = setup_manager(config)
        manager.ai.model_dialogue = True
        async def interpret(*args, **kwargs):
            return dict(task='photograph', place_id='sem_building', category='', nearest=False,
                        question='청운관 정문 사진 한 장 촬영', reply='지도에 표시할 접근 지점을 살펴볼게요.')
        manager.ai.interpret = interpret
        chat = Conversation(manager, None, manager.ai)
        await chat.submit('청운관 정문에서 사진 한 장 찍어줘', 'inferred', 'thread'); await chat.task
        offered = chat.clarification('thread')
        assert offered['inferred'] and offered['options']
        ctx = chat.map_context('thread')
        point = dict(x=2., y=-2., map_fingerprint=manager.catalog.fingerprint, context_id=ctx['id'])
        await chat.submit('지도에 표시한 지점에 도착하도록 이어서 계획해 줘', 'direct-alternative', 'thread', map_target=point)
        await chat.task
        revised = chat.preview('thread')
        assert chat.clarification('thread') is None
        assert revised['decision']['task'] == 'photograph'
        assert revised['plan']['photo_count'] == 1
        assert revised['plan']['user_destination'] == {'x': 2., 'y': -2.}
        assert revised['plan']['stops'][0]['pose']['x'] == 2.
        assert revised['plan']['stops'][0]['pose']['y'] == -2.
        assert revised['approval'] == 'destination_pending'
        assert not manager.history() and not manager.bridge.calls
        await chat.close(); await manager.close()
    asyncio.run(run())


def test_area_requirement_is_a_real_notice_and_preserves_rectangle_context(config, monkeypatch):
    async def run():
        from campus_mission.observation_task import EntranceAreaRequired
        original = '청운관 정문 주변 반경 20m 전체에 사람이 많은지 확인해줘'
        chat, manager = entrance_service(config, objective='청운관 정문 사람 수 확인')
        # No supported boundary is available. A real planning result must not
        # be invented from the generated proposal question.
        def unavailable(request, start=None):
            raise EntranceAreaRequired(manager.catalog.places['gate'], request['task'], original)
        monkeypatch.setattr(manager, 'observation_plan', unavailable)
        await chat.submit(original, 'wide', 'thread'); await chat.task
        ctx = chat.map_context('thread')
        assert ctx['task'] == 'inspect' and ctx['question'] == original
        assert ctx['source_text'] == original
        assert ctx['selection_kind'] == 'rectangle'
        assert ctx['target_name'] == '청운관'
        assert chat.preview('thread') is None and chat.clarification('thread') is None
        assert [m['role'] for m in chat.history('thread')] == ['user', 'system']
        assert '영역으로 표시' in chat.history('thread')[-1]['text']
        point = dict(x=.5, y=-.5, map_fingerprint=ctx['map_fingerprint'], context_id=ctx['id'])
        with pytest.raises(ValueError, match='영역으로 표시'):
            await chat.submit('여기', 'wrong-shape', 'thread', map_target=point)
        assert len(chat.history('thread')) == 2
        region = dict(kind='rectangle', points=[[-3., -3.], [3., -3.], [3., 3.], [-3., 3.]],
                      map_fingerprint=ctx['map_fingerprint'], context_id=ctx['id'])
        await chat.submit('지도에 그린 구간을 탐색하도록 이어서 계획해 줘', 'region', 'thread', map_target=region)
        await chat.task
        plan = chat.preview('thread')
        assert plan['decision']['task'] == 'inspect'
        assert original in plan['decision']['question']
        assert plan['decision']['source_text'] == original
        assert plan['plan']['source'] == 'user_map_region'
        assert plan['approval'] == 'destination_pending'
        assert chat.map_context('thread')['selection_kind'] == 'rectangle'
        assert manager.ai.calls == 1 and not manager.history() and not manager.bridge.calls
        await chat.close(); await manager.close()
    asyncio.run(run())


def test_failed_plan_does_not_publish_generated_success_or_fictional_destination(config, monkeypatch):
    async def run():
        chat, manager = entrance_service(config)
        def blocked(*args, **kwargs):
            raise ValueError('선택한 도착점에는 로버가 안전하게 설 공간이 부족해요.')
        monkeypatch.setattr(manager, 'observation_plan', blocked)
        await chat.submit('청운관 정문 쪽 사람 확인해줘', 'blocked', 'thread'); await chat.task
        assert chat.state['phase'] == 'failed' and chat.preview('thread') is None
        messages = chat.history('thread')
        assert [m['role'] for m in messages] == ['user', 'system']
        assert messages[-1]['text'] == '선택한 도착점에는 로버가 안전하게 설 공간이 부족해요.'
        assert not manager.history() and not manager.bridge.calls
        await chat.close(); await manager.close()
    asyncio.run(run())


@pytest.mark.parametrize('stage', ['destination', 'drive'])
def test_suggested_area_cannot_use_a_review_from_an_older_display_revision(config, stage):
    async def run():
        chat, manager = entrance_service(config)
        manager.catalog.display['revision'] = 'r1'
        await chat.submit('청운관 정문 쪽 사람 확인해줘', 'area', 'thread'); await chat.task
        plan = chat.preview('thread')
        plan['plan'].update(source='suggested_observation_area', display_revision='r1')
        chat.save_plan('thread', plan)
        assert chat.map_view('thread')['preview']
        if stage == 'drive':
            await chat.confirm_destination('thread', 'area'); await chat.task
            assert chat.preview('thread')['approval'] == 'pending'
        manager.catalog.display['revision'] = 'r2'
        shown = chat.map_view('thread')
        assert shown['preview'] is None and shown['map_context'] is None
        assert '바뀌어' in shown['map_notice']
        with pytest.raises(ValueError, match='변경'):
            if stage == 'destination':
                await chat.confirm_destination('thread', 'area')
            else:
                await chat.execute_plan('thread', 'area')
        assert not manager.history()
        assert not any(op in ('navigate', 'capture', 'prepare_vehicle') for op, _ in manager.bridge.calls)
        await chat.close(); await manager.close()
    asyncio.run(run())
