"""Replays the café destination review that lost the business-status request."""
import asyncio
import json

import pytest

from campus_mission.ai import AI
from campus_mission.catalog import Place, Pose
from campus_mission.conversation import Conversation
from campus_mission.manager import Manager
from campus_mission.place_clarification import affirms_place
from test_mission import config, FakeBridge
from test_plan_refinement import cafe_catalog


CAFE = 'place_1795063519421'
REQUEST = '파라다이스 카페가 지금 영업중인지 확인해줄 수 있어?'
OBJECTIVE = '파라다이스 카페 영업 상태 확인'
REAFFIRM = '아니 방금 거기 맞아 파라다이스 카페'
BAD_REPLY = '파라다이스 카페 입구와 중앙 유리 출입부는 같은 곳이에요. 지금 바로 영업 상태를 확인하고 사진으로 보여드릴게요!'


def model_return(intent, target, objective, reply):
    return {'intent':intent, 'target':target, 'objective':objective, 'reply':reply}


def service(config, answers):
    catalog = cafe_catalog(config)
    catalog.save(Place(id=CAFE, name='파라다이스 카페', note='정문',
                       observation_pose=Pose(x=0, y=2, yaw=1.57)))
    ai = AI()
    async def request(payload):
        if 'tools' not in payload and payload['text']['format']['name']=='spatial_plan':
            answer = {'selection':[1], 'reply':'지도에 표시한 카페 출입부가 맞나요?'}
            return {'output':[{'type':'message','content':[{'type':'output_text','text':json.dumps(answer)}]}]}
        if 'tools' not in payload:
            assert payload['text']['format']['name'] == 'grounded_reply'
            reply = '주행을 허가해 주시면 파라다이스 카페에 들러서 영업 중인지 살펴볼게요. 지도에 표시한 도착점이 맞나요?'
            return {'output':[{'type':'message','content':[{'type':'output_text','text':json.dumps({'reply':reply})}]}]}
        return {'output':[{'type':'function_call','name':'propose_mission',
                           'arguments':json.dumps(answers.pop(0))}]}
    ai.request = request
    manager = Manager(catalog, FakeBridge(), ai, config['data_dir'])
    return Conversation(manager, None, ai), manager


@pytest.mark.parametrize('revision', ['button', 'speech', 'current_card', 'planned_route'])
def test_cafe_reaffirmation_preserves_verified_pose_and_inspection_before_route(config, revision):
    async def run():
        answers = [model_return('inspect', CAFE, OBJECTIVE, '지도에 표시한 카페 위치가 맞나요?')]
        if revision == 'speech':
            # The model performs a focused second pass for a spoken revision.
            answers.extend([model_return('revise_plan', '', '', '어느 위치를 바꿀까요?')] * 2)
        answers.append(model_return('clarify', 'ask:inspect', OBJECTIVE, BAD_REPLY))
        chat, manager = service(config, answers)
        try:
            initial_request = REQUEST + ' 도착하면 사진 두 장을 찍어 줘.' if revision == 'planned_route' else REQUEST
            await chat.submit(initial_request, 'first', 'thread')
            await chat.task
            original = chat.map_view('thread')['preview']
            assert original['plan']['observation_task']['references'][0]['id'] == 'sem_cafe_door'
            if revision in ('button', 'planned_route'):
                if revision == 'planned_route':
                    assert original['plan']['photo_quantity']['count'] == 2
                    await chat.confirm_destination('thread', 'first', original['review_id'])
                    await chat.task
                    original = chat.map_view('thread')['preview']
                    assert original['approval'] == 'pending' and original['route']['legs']
                await chat.revise_plan('thread', 'first', original['review_id'])
            elif revision == 'speech':
                await chat.submit('목적지를 수정할게요', 'revise', 'thread')
                await chat.task
                assert chat.preview('thread')['approval'] == 'revision_requested'
            prior_calls = list(manager.bridge.calls)
            await chat.submit(REAFFIRM, 'again', 'thread')
            await chat.task
            current = chat.map_view('thread')
            restored = current['preview']
            assert not answers and not current['clarification']
            assert restored['approval'] == 'destination_pending' and restored['request_key'] == 'again'
            assert restored['route']['status'] == 'awaiting_destination' and not restored['route']['legs']
            assert restored['decision']['question'] == current['map_context']['question'] == OBJECTIVE
            assert restored['decision']['place_id'] == CAFE and restored['plan'] == original['plan']
            assert current['map_context']['id'] == 'again' and original['review_id'] != restored['review_id']
            assert BAD_REPLY not in [m['text'] for m in chat.history('thread')]
            assert not manager.history() and manager.bridge.calls == prior_calls
            with pytest.raises((RuntimeError, ValueError)):
                await chat.confirm_destination('thread', 'first', original['review_id'])
            with pytest.raises(ValueError):
                await chat.execute_plan('thread', 'again', restored['review_id'])
            await chat.confirm_destination('thread', 'again', restored['review_id'])
            await chat.task
            assert chat.preview('thread')['approval'] == 'pending'
            assert manager.bridge.calls and all(op=='plan' for op,_ in manager.bridge.calls)
        finally:
            await chat.close()
            await manager.close()
    asyncio.run(run())


@pytest.mark.parametrize('text', [
    '아니 거기 아니야 파라다이스 카페', '거기 맞아?', '아니 방금 거기 맞아 파라다이스 카페 후문',
    '거기 맞아 근데 벤치도 찍어 줘', '거기 맞았는데 이젠 누리관', '아니 방금 거기 맞아 청운관',
    '파라다이스 카페가 맞는지 몰라', '당장은 출발하지 마', '거기 맞아 사진은 두 장 찍어줘',
])
def test_reaffirmation_cannot_absorb_another_place_task_or_uncertainty(text):
    assert not affirms_place(text, ['파라다이스 카페 중앙 유리 출입부', '파라다이스 카페'], allow_bare=True)


def test_catalog_changed_during_inference_does_not_reopen_old_approval(config):
    async def run():
        answers = [model_return('inspect', CAFE, OBJECTIVE, '지도에 표시한 카페 위치가 맞나요?'),
                   model_return('clarify', 'ask:inspect', OBJECTIVE, BAD_REPLY)]
        chat, manager = service(config, answers)
        try:
            await chat.submit(REQUEST, 'first', 'thread')
            await chat.task
            original = chat.map_view('thread')['preview']
            await chat.revise_plan('thread', 'first', original['review_id'])
            request = chat.ai.request
            async def update_catalog(payload):
                operator = manager.catalog.places[CAFE]
                manager.catalog.save(operator.model_copy(update={'note':'재확인 필요'}))
                return await request(payload)
            chat.ai.request = update_catalog
            await chat.submit(REAFFIRM, 'again', 'thread')
            await chat.task
            assert chat.map_view('thread')['preview'] is None
            with pytest.raises((ValueError, RuntimeError)):
                await chat.confirm_destination('thread', 'first', original['review_id'])
            assert not answers and not manager.bridge.calls and not manager.history()
        finally:
            await chat.close()
            await manager.close()
    asyncio.run(run())


def test_fresh_ambiguous_candidate_list_asks_instead_of_claiming_equivalent_entrances(config):
    async def run():
        answers = [model_return('clarify', 'ask:inspect', OBJECTIVE, BAD_REPLY)]
        chat, manager = service(config, answers)
        try:
            await chat.submit('파라다이스 카페', 'fresh', 'thread')
            await chat.task
            choice = chat.clarification('thread')
            last = chat.history('thread')[-1]
            assert choice and choice['offer_message_id'] == last['id']
            assert '번호' in last['text'] and BAD_REPLY != last['text']
            assert last['role'] == 'system' and not manager.bridge.calls
        finally:
            await chat.close()
            await manager.close()
    asyncio.run(run())


@pytest.mark.parametrize('first_answer', ['1번 청운관을 말한 거야', '2번 청운관 맞아요', '둘 다 맞아요'])
def test_candidate_number_name_or_model_disagreement_keeps_choices_for_retry(config, first_answer):
    from campus_mission.place_clarification import location_choices
    from test_mission import catalog
    from test_model_dialogue_controls import ModelAI, response

    async def run():
        current = catalog(config)
        ch = Place(id='ch', name='청운관', observation_pose=Pose(x=0, y=2, yaw=0))
        current.save(ch)
        ai = ModelAI(response('select_candidate', '1번으로 정할게요!', selection=1),
                     response('select_candidate', '청운관 위치를 확인해 주세요.', selection=2))
        manager = Manager(current, FakeBridge(), ai, config['data_dir'])
        chat = Conversation(manager, None, ai)
        try:
            pending = location_choices(current, [current.places['nuri'], ch], '목적지로 가줘', 'navigate')
            pending['offer_message_id'] = chat.message('thread', 'system', '어느 곳인가요?')
            chat.set_clarification('thread', pending)
            await chat.submit(first_answer, 'ambiguous', 'thread')
            await chat.task
            again = chat.map_view('thread')['clarification']
            assert again['id'] == pending['id'] and again['options'] == pending['options']
            assert again['offer_message_id'] == chat.history('thread')[-1]['id']
            assert chat.preview('thread') is None and not manager.bridge.calls
            await chat.submit('2번 청운관을 말한 거야', 'retry', 'thread')
            await chat.task
            assert not chat.clarification('thread') and len(ai.turns) == 2
            assert chat.preview('thread')['plan']['target_id'] == ch.id
            assert chat.preview('thread')['approval'] == 'destination_pending'
            assert not manager.history() and not manager.bridge.calls
        finally:
            await chat.close()
            await manager.close()
    asyncio.run(run())


def test_number_distinguishes_candidates_with_identical_display_names():
    from campus_mission.place_clarification import selection
    pending = {'options':[{'id':'north', 'name':'중앙문', 'number':1},
                          {'id':'south', 'name':'중앙문', 'number':2}]}
    assert selection(pending, '중앙문 맞아요') == 'ambiguous'
    assert selection(pending, '2번 중앙문 맞아요') == 'south'
