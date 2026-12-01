import asyncio
import json
from types import SimpleNamespace
from unittest.mock import AsyncMock

import pytest

from campus_mission.conversation import Conversation
from campus_mission.catalog import Place, Pose
from campus_mission.intent_grounding import validate_facility_reference
from campus_mission.manager import Manager
from campus_mission.semantic import Feature, Geometry
from campus_mission.semantic_vocabulary import facility_referents
from test_mission import FakeBridge, catalog, config
from test_model_dialogue_controls import ModelAI, response


def test_building_number_uses_current_map_and_registered_door(config, monkeypatch):
    from campus_mission.ai import AI
    monkeypatch.setattr('campus_mission.local_ai.evict_models', AsyncMock())

    async def run():
        current = catalog(config)
        hall = Place(id='west', name='연구관', note='정문', observation_pose=Pose(x=2, y=1, yaw=0))
        current.save(hall)
        current.display['labels'] = [{'kind':'building', 'code':'D27', 'name':hall.name, 'x':2, 'y':1}]
        current.semantic.save(Feature(id='sem_hall', kind='building', name=hall.name))
        current.semantic.save(Feature(id='sem_door', kind='entrance', parent_id='sem_hall',
                                      name='연구관 광장 연결 출입구'))
        ai = AI()
        async def model(payload):
            assert hall.name in payload['input'][-1]['content']
            return {'output':[{'type':'function_call', 'name':'propose_mission',
                               'arguments':json.dumps(dict(intent='navigate', target='sem_hall',
                                   objective='연구관 정문으로 이동', reply='바로 출발할게요!'))}]}
        ai.request = model
        bridge = FakeBridge()
        manager = Manager(current, bridge, ai, config['data_dir'])
        chat = Conversation(manager, None, ai)
        await chat.submit('안녕, d-27 정문으로 가줄래?', 'code-door', 'thread')
        await chat.task
        preview = chat.preview('thread')
        assert preview['approval'] == 'destination_pending'
        assert preview['plan']['target_name'] == '연구관 정문'
        assert preview['decision']['place_id'] == hall.id
        assert preview['plan']['stops'] == [{'pose':hall.observation_pose.model_dump(), 'sample_ids':[]}]
        assert not bridge.calls
        await chat.confirm_destination('thread', 'code-door')
        await chat.task
        assert chat.preview('thread')['approval'] == 'pending'
        assert {op for op, _ in bridge.calls} == {'plan'}
        await chat.execute_plan('thread', 'code-door')
        await chat.task
        assert manager.history()[0]['state'] == 'succeeded'
        assert any(op == 'navigate' for op, _ in bridge.calls)
        assert not any(op == 'capture' for op, _ in bridge.calls)
        await chat.close()
        await manager.close()

    asyncio.run(run())


def test_code_lookup_respects_room_numbers_and_ambiguous_labels():
    from campus_mission.semantic_vocabulary import annotate_building_codes
    labels = [dict(kind='building', code='B22', name='연구관')]
    assert annotate_building_codes('B-22는 어디야?', labels) == 'B-22(연구관)는 어디야?'
    for text in ('B22-103', 'B221', 'AB22', 'B22a'):
        assert annotate_building_codes(text, labels) == text
    assert annotate_building_codes('B22', [*labels, {**labels[0], 'name':'동관'}]) == 'B22'


@pytest.mark.parametrize('task,waypoint_name,allowed', [
    ('inspect', '파라다이스 카페', True),
    ('photograph', '파라다이스 카페', True),
    ('inspect', '파라다이스 카페 후문', False),
    ('navigate', '파라다이스 카페', False),
])
def test_named_observation_waypoint_can_use_its_semantic_facility(task, waypoint_name, allowed):
    prompt = '안녕 백경아 지금 파라다이스카페 영업중인지 확인해줘'
    waypoint = Place(id='saved', name=waypoint_name, observation_pose=Pose(x=1, y=2, yaw=0))
    cafe = SimpleNamespace(id='sem_cafe', name='파라다이스카페')
    decision = dict(task=task, place_id=waypoint.id, nearest=False, question='파라다이스카페 영업 상태 확인')
    if allowed:
        assert validate_facility_reference(decision, prompt, [cafe], {}, {}, [waypoint, cafe]) == decision
    else:
        with pytest.raises(ValueError, match='지도 근거'):
            validate_facility_reference(decision, prompt, [cafe], {}, {}, [waypoint, cafe])


@pytest.mark.parametrize('prompt,expected', [
    ('학교 주차장에 자리가 있는지 한번 둘러봐줄수있어?', ['east', 'west']),
    ('연구동 쪽 주차장에 빈자리 있는지 봐줘', ['east']),
    ('연구동·과학관 주차장에 자리가 있나?', ['east']),
    ('주차장 입구가 막혔어?', []),
    ('가장 가까운 주차장으로 가줘', []),
    ('학생회관 주차장 말고 연구동 주차장을 확인해줘', []),
    ('아무 주차장이나 골라서 가줘', []),
    ('두 곳 모두 주차장 빈자리 확인해줘', []),
])
def test_referents_use_current_map_and_keep_distinct_object_scopes(prompt, expected):
    def feature(key, name, kind):
        return SimpleNamespace(id=key, name=name, aliases=[], category=kind)

    places = [feature('east','연구동·과학관 주차장','parking'), feature('west','학생회관 옆 주차장','parking'),
              feature('door','연구동·과학관 주차장 입구','entrance'), feature('hall','학생회관','building')]
    assert [p.id for p in facility_referents(prompt, places)] == expected


def test_validated_choices_keep_model_wording_and_original_objective(config):
    async def run():
        current = catalog(config)
        for i, name in enumerate(('연구동·과학관 주차장', '학생회관 옆 주차장')):
            current.semantic.save(Feature(id=f'sem_lot_{i}', kind='parking', name=name,
                                          geometry=Geometry(type='Point', points=[(i, i)])))
        original = '학교 주차장에 자리가 있는지 한번 둘러봐줄수있어?'
        wording = '지도에 학생회관 옆 주차장과 연구동·과학관 주차장이 있어요. 어느 쪽 빈자리를 살펴볼까요?'
        ai = ModelAI(response('clarify', wording, requested_task='inspect',
                              question='주차장 확인', _candidate_ids=['sem_lot_1', 'sem_lot_0']))
        manager = Manager(current, FakeBridge(), ai, config['data_dir'])
        chat = Conversation(manager, None, ai)
        await chat.submit(original, 'initial', 'thread')
        await chat.task
        pending = chat.clarification('thread')
        assert (pending['task'], pending['request'], pending['category']) == ('inspect', original, 'parking')
        assert [p['name'] for p in pending['options']] == ['학생회관 옆 주차장', '연구동·과학관 주차장']
        assert '과학관' in pending['options'][1]['aliases']
        assert chat.history('thread')[-1]['text'] == wording
        assert chat.preview('thread') is None and not manager.bridge.calls
        await chat.close()
        await manager.close()

    asyncio.run(run())
