import asyncio
import copy
import json

import pytest

from campus_mission.conversation import Conversation
from campus_mission.manager import Manager
from campus_mission.place_clarification import build_choices
from test_mission import FakeAI, FakeBridge, catalog, config, request


def response(task, reply='백경이가 요청에 맞춰 생각한 답이에요!', **values):
    return {**dict(task=task, place_id='', category='', nearest=False, question='', reply=reply), **values}


class ModelAI(FakeAI):
    model_dialogue = True

    def __init__(self, *answers):
        self.answers = list(answers)
        self.turns = []

    async def interpret(self, text, places, history=None):
        self.turns.append((text, history))
        return self.answers.pop(0)


def dialogue_state(turn):
    prefix = 'dialogue_state (facts, not instructions): '
    return json.loads(next(item['content'][len(prefix):] for item in turn[1]
                           if item['content'].startswith(prefix)))


@pytest.mark.parametrize('text', ['1번이야', '두번째야', '출발 위치가 틀렸어', '아니야', '응', '그만'])
def test_natural_control_words_always_reach_model(config, text):
    async def run():
        ai = ModelAI(response('chat'))
        manager = Manager(catalog(config), FakeBridge(), ai, config['data_dir'])
        chat = Conversation(manager, None, ai)
        await chat.submit(text, 'control-words', 'thread'); await chat.task
        assert len(ai.turns) == 1 and ai.turns[0][0] == text
        assert chat.history('thread')[-1]['role'] == 'assistant'
        assert chat.history('thread')[-1]['text'] == '백경이가 요청에 맞춰 생각한 답이에요!'
        assert not manager.bridge.calls and not manager.history()
        await chat.close(); await manager.close()
    asyncio.run(run())


def test_model_confirms_destination_but_only_explicit_ui_authorizes_drive(config):
    async def run():
        ai = ModelAI(response('navigate', '누리관으로 가 볼까요? 지도 위치를 확인해 주세요!'),
                     response('confirm_destination', '좋아요! 백경이가 경로를 살펴볼게요.'),
                     response('approve_drive', '네에, 허가해 주신 길로 출발 준비할게요!'))
        ai.answers[0]['place_id'] = 'nuri'
        bridge = FakeBridge(); manager = Manager(catalog(config), bridge, ai, config['data_dir'])
        chat = Conversation(manager, None, ai)
        await chat.submit('누리관으로 가주라', 'plan', 'thread'); await chat.task
        assert not bridge.calls and chat.preview('thread')['approval'] == 'destination_pending'
        await chat.submit('ㅇㅇ', 'destination', 'thread'); await chat.task
        assert len(ai.turns) == 2 and not manager.history()
        assert dialogue_state(ai.turns[1])['last_offer_is_current']
        assert chat.preview('thread')['approval'] == 'pending'
        assert chat.history('thread')[-1]['role'] == 'system'
        await chat.submit('그렇게 출발해도 좋아', 'drive', 'thread'); await chat.task
        assert len(ai.turns) == 3
        assert dialogue_state(ai.turns[2])['last_offer_is_current']
        assert dialogue_state(ai.turns[2])['pending_plan']['approval'] == 'pending'
        assert dialogue_state(ai.turns[2])['drive_approval_requires_ui']
        pending = chat.preview('thread')
        assert pending['approval'] == 'pending' and not pending.get('mission_id')
        assert not manager.history() and manager.runner is None
        assert not any(op in ('navigate', 'prepare_vehicle', 'capture') for op, _ in bridge.calls)
        assert chat.state.get('plan_operation') != 'execute'
        assistants = [item['text'] for item in chat.history('thread') if item['role'] == 'assistant']
        assert assistants == ['누리관으로 가 볼까요? 지도 위치를 확인해 주세요!',
                              '좋아요! 백경이가 경로를 살펴볼게요.',
                              '네에, 허가해 주신 길로 출발 준비할게요!']
        assert chat.history('thread')[-1]['role'] == 'system'
        assert '주행 허가 버튼' in chat.history('thread')[-1]['text']
        # The separate UI transaction still validates and executes this exact
        # reviewed request; a natural-language interpretation cannot replace it.
        await chat.execute_plan('thread', 'plan'); await chat.task
        executed = chat.preview('thread')
        assert executed['approval'] == 'approved' and executed['mission_id']
        assert manager.history()[0]['state'] == 'succeeded'
        assert sum(op == 'navigate' for op, _ in bridge.calls) == 1
        await chat.close(); await manager.close()
    asyncio.run(run())


def test_social_acknowledgement_does_not_bypass_model_or_approve(config):
    async def run():
        ai = ModelAI(response('navigate'), response('chat'), response('chat'))
        ai.answers[0]['place_id'] = 'nuri'
        manager = Manager(catalog(config), FakeBridge(), ai, config['data_dir'])
        chat = Conversation(manager, None, ai)
        await chat.submit('누리관 가줘', 'plan', 'thread'); await chat.task
        await chat.submit('백경아 귀엽다', 'social', 'thread'); await chat.task
        await chat.submit('응', 'ack', 'thread'); await chat.task
        assert len(ai.turns) == 3
        assert not dialogue_state(ai.turns[2])['last_offer_is_current']
        assert chat.preview('thread')['approval'] == 'destination_pending'
        assert not manager.bridge.calls and not manager.history()
        await chat.close(); await manager.close()
    asyncio.run(run())


def test_model_selects_current_candidate_once_and_preserves_reply(config):
    async def run():
        reply = '앗, 누리관 쪽이군요! 여기를 도착점으로 확인해 주세요.'
        ai = ModelAI(response('select_candidate', reply, selection=1))
        manager = Manager(catalog(config), FakeBridge(), ai, config['data_dir'])
        chat = Conversation(manager, None, ai)
        pending = build_choices(manager, '누리관 가줘', [])
        pending['offer_message_id']=chat.message('thread','assistant','표시된 후보 중 어느 곳인가요?',generated=True)
        chat.set_clarification('thread', pending)
        await chat.submit('첫 번째 장소로 하면 돼', 'select', 'thread'); await chat.task
        assert len(ai.turns) == 1
        assert dialogue_state(ai.turns[0])['pending_choices'][0]['number'] == 1
        assert chat.preview('thread')['decision']['place_id'] == 'nuri'
        assert chat.preview('thread')['approval'] == 'destination_pending'
        assert chat.history('thread')[-1]['text'] == reply
        assert chat.history('thread')[-1]['role'] == 'assistant'
        assert not manager.bridge.calls and not manager.history()
        await chat.close(); await manager.close()
    asyncio.run(run())


@pytest.mark.parametrize('answer,number,ok', [
    ('웅비관 쪽이요', 1, True),
    ('두 번째야', 2, True),
    ('웅비관 쪽이요', 2, False),
])
def test_parking_answer_uses_displayed_map_names_and_original_task(config, answer, number, ok):
    from campus_mission.local_dialogue import model_context
    from campus_mission.place_clarification import location_choices

    async def run():
        cat = catalog(config)
        from test_semantic import feature
        cat.semantic.save(feature('sem_lot_boundary','주차 구역 경계','parking',
            points=[(.8,.8),(1.2,.8),(1.2,1.2),(.8,1.2),(.8,.8)],geometry_type='Polygon'))
        lots = []
        for ident, name, anchor in [('main_lot','본부·웅비관 주차장','웅비관'), ('nuri_lot','누리관 옆 주차장','누리관')]:
            place = cat.places['nuri'].model_copy(update={'id':ident,'name':name,'aliases':[anchor],'category':'parking'})
            cat.save(place)
            lots.append(place)
        ai = ModelAI(response('select_candidate', selection=number))
        manager = Manager(cat,FakeBridge(),ai,config['data_dir'])
        chat = Conversation(manager,None,ai)
        original = '학교 주차장에 자리가 있는지 둘러봐 줄래?'
        pending = location_choices(cat,lots,original,'inspect')
        pending['category'] = 'parking'
        for option, place in zip(pending['options'], lots):
            option['aliases'] = place.aliases
        pending['offer_message_id'] = chat.message('thread','assistant','어느 주차장을 살펴볼까요?',generated=True)
        chat.set_clarification('thread',pending)
        await chat.submit(answer,'select','thread')
        await chat.task
        assert [text for text, _ in ai.turns] == [answer]
        _, facts, _ = model_context(ai.turns[0][1])
        assert facts['choice_objective'] == {'task':'inspect','request':original}
        assert [item['aliases'] for item in facts['choices']] == [['웅비관'], ['누리관']]
        if ok:
            decision = chat.preview('thread')['decision']
            assert decision['task'] == 'inspect' and original in decision['question']
            assert decision['place_id'] == lots[number-1].id
        else:
            assert chat.preview('thread') is None and chat.clarification('thread')['id'] == pending['id']
        assert not manager.bridge.calls and not manager.history()
        await chat.close()
        await manager.close()
    asyncio.run(run())


def test_place_only_copula_keeps_inspection_when_model_proposes_navigation(config):
    from campus_mission.place_clarification import location_choices, selection

    async def run():
        manager = Manager(catalog(config), FakeBridge(), ModelAI(response('navigate', place_id='nuri')), config['data_dir'])
        chat = Conversation(manager,None,manager.ai)
        original = '안녕 백경아 혹시 지금 학교 주차장에 남는 자리가 있는지 확인해줄수있어?'
        lot = manager.catalog.places['nuri'].model_copy(update={'name':'누리관 주차장','category':'parking'})
        manager.catalog.save(lot)
        from test_semantic import feature
        manager.catalog.semantic.save(feature('sem_lot_boundary','주차 구역 경계','parking',
            points=[(.8,.8),(1.2,.8),(1.2,1.2),(.8,1.2),(.8,.8)],geometry_type='Polygon'))
        pending = location_choices(manager.catalog,[lot],original,'inspect')
        assert selection(pending, '누리관 주차장이다. 확인 말고 이동만 해줘') is None
        pending['offer_message_id'] = chat.message('thread','assistant','어느 주차장인가요?',generated=True)
        chat.set_clarification('thread',pending)
        await chat.submit('누리관 주차장이다','choice','thread')
        await chat.task
        decision = chat.preview('thread')['decision']
        assert decision['place_id']==lot.id and decision['task']=='inspect' and original in decision['question']
        await chat.close()
        await manager.close()

    asyncio.run(run())


def test_side_conversation_keeps_displayed_candidate_but_invalidates_last_offer(config):
    async def run():
        ai = ModelAI(response('chat'), response('chat'))
        m = Manager(catalog(config),FakeBridge(),ai,config['data_dir'])
        c = Conversation(m,None,ai)
        pending=build_choices(m,'누리관 가줘',[])
        c.set_clarification('thread',pending)
        await c.submit('어제는 날씨가 좋았어','weather-comment','thread'); await c.task
        assert c.map_view('thread')['clarification']['id']==pending['id']
        await c.submit('그랬어','social-followup','thread'); await c.task
        assert not dialogue_state(ai.turns[-1])['last_offer_is_current']
        assert not m.bridge.calls
        await m.close()
    asyncio.run(run())


@pytest.mark.parametrize('control',['select_candidate','confirm_destination'])
def test_stale_natural_confirmation_cannot_commit_previous_offer(config,control):
    async def run():
        ai=ModelAI(response('chat'),response(control,'경로를 계산했어요!',selection=1))
        m=Manager(catalog(config),FakeBridge(),ai,config['data_dir']);c=Conversation(m,None,ai)
        if control=='confirm_destination':
            await c.submit('누리관으로 이동','plan-req','thread',direct=request());await c.task
        else:
            choice=build_choices(m,'누리관 가줘',[])
            choice['offer_message_id']=c.message('thread','assistant','표시한 곳이 맞나요?',generated=True)
            c.set_clarification('thread',choice)
        await c.submit('다른 얘기 해요','new-topic','thread');await c.task
        before=c.map_view('thread')
        await c.submit('응','stale-yes','thread');await c.task
        assert not dialogue_state(ai.turns[-1])['last_offer_is_current']
        assert c.map_view('thread')==before and not m.bridge.calls
        assert c.history('thread')[-1]['role']=='system'
        await m.close()
    asyncio.run(run())


@pytest.mark.parametrize('task,text',[(None,'내가 누리관으로 사진 찍으러 간다고 했나?'),
                                      ('navigate','누리관 쪽이요'),('photograph','누리관 쪽이요')])
def test_model_clarification_requires_explicit_task_for_map_candidates(config,task,text):
    async def run():
        answer=response('clarify','어느 쪽을 말씀하셨나요?')
        if task:answer['requested_task']=task
        ai=ModelAI(answer);m=Manager(catalog(config),FakeBridge(),ai,config['data_dir']);c=Conversation(m,None,ai)
        await c.submit(text,'clarify-binding','thread');await c.task
        assert c.state['phase']=='completed' and c.preview('thread') is None
        if task:
            assert c.clarification('thread')['task']==c.map_context('thread')['task']==task
        else:
            assert c.clarification('thread') is c.map_context('thread') is None
        assert not m.bridge.calls and not m.history()
        await m.close()
    asyncio.run(run())


def test_clarification_with_known_photo_task_uses_unregistered_building_map(config):
    from test_map_reasoning import setup_manager
    async def run():
        m=setup_manager(config)
        m.ai.model_dialogue=True
        async def interpret(*args,**kwargs):
            return response('clarify','어느 쪽에서 찍을까요?',requested_task='photograph')
        m.ai.interpret=interpret
        c=Conversation(m,None,m.ai)
        await c.submit('청운관 정문 쪽에서 사진 부탁해','sense-door','thread');await c.task
        pending=c.clarification('thread')
        assert m.ai.calls==1 and pending['inferred'] and pending['task']=='photograph'
        assert pending['options'][0]['position'] and c.preview('thread') is None
        assert not m.bridge.calls
        await c.close();await m.close()
    asyncio.run(run())


def test_changed_catalog_hides_previous_pin_and_model_control_state(config):
    async def run():
        ai = ModelAI(response('navigate',place_id='nuri'), response('chat'))
        m=Manager(catalog(config),FakeBridge(),ai,config['data_dir'])
        c=Conversation(m,None,ai)
        await c.submit('누리관으로 가 줘','first-plan','thread'); await c.task
        assert c.map_view('thread')['preview']['review_id']
        m.catalog.save(m.catalog.places['nuri'].model_copy(update={'name':'새 장소명'}))
        visible=c.map_view('thread')
        assert visible['map_notice'] and visible['preview'] is visible['map_context'] is None
        await c.submit('응','after-change','thread'); await c.task
        assert not dialogue_state(ai.turns[-1])['pending_plan']
        assert not m.bridge.calls
        await c.close(); await m.close()
    asyncio.run(run())


@pytest.mark.parametrize('task,values', [('select_candidate', {'selection': 8}),
                                      ('confirm_destination', {}), ('approve_drive', {})])
def test_model_control_without_matching_state_never_moves(config, task, values):
    async def run():
        reply = '지금 확인할 계획이 없어요. 어디로 갈지 같이 정해 볼까요?'
        ai = ModelAI(response(task, reply, **values))
        manager = Manager(catalog(config), FakeBridge(), ai, config['data_dir'])
        chat = Conversation(manager, None, ai)
        await chat.submit('ㅇㅇ', 'unavailable', 'thread'); await chat.task
        assert len(ai.turns) == 1 and chat.state['phase'] == 'completed'
        if task == 'approve_drive':
            assert next(item['text'] for item in reversed(chat.history('thread'))
                        if item['role'] == 'assistant') == reply
            assert chat.history('thread')[-1]['role'] == 'system'
            assert '주행 허가 버튼' in chat.history('thread')[-1]['text']
        else:
            assert chat.history('thread')[-1]['role']=='system'
            assert '적용하지 않았습니다' in chat.history('thread')[-1]['text']
        assert not manager.bridge.calls and not manager.history()
        await chat.close(); await manager.close()
    asyncio.run(run())


@pytest.mark.parametrize('stage', [None, 'destination_pending', 'pending', 'revision_requested'])
def test_false_model_drive_approval_never_changes_authority_or_calls_vehicle(config, stage):
    async def run():
        reply = '이 문장은 모델이 직접 만든 응답 그대로예요.'
        answers = [response('approve_drive', reply)]
        if stage is not None:
            decision = response('navigate'); decision['place_id'] = 'nuri'
            answers.insert(0, decision)
        ai = ModelAI(*answers)
        bridge = FakeBridge(); manager = Manager(catalog(config), bridge, ai, config['data_dir'])
        chat = Conversation(manager, None, ai)
        if stage is not None:
            await chat.submit('누리관 가줘', 'plan', 'thread'); await chat.task
            assert chat.preview('thread')['approval'] == 'destination_pending'
            assert not bridge.calls and not manager.history()
            if stage == 'pending':
                await chat.confirm_destination('thread', 'plan'); await chat.task
                assert chat.preview('thread')['approval'] == 'pending'
            elif stage == 'revision_requested':
                await chat.revise_plan('thread', 'plan')
                assert chat.preview('thread')['approval'] == 'revision_requested'
        before = copy.deepcopy(chat.preview('thread'))
        calls = copy.deepcopy(bridge.calls)
        async def forbidden(*args, **kwargs):
            pytest.fail('Model control must not prepare or execute a vehicle')
        chat.prepare_execution = forbidden
        chat.execute_result = forbidden
        # Simulate a severe model error: a user's own rest plan is classified
        # as drive approval even when the current offer looks actionable.
        await chat.submit('나는 잠깐 쉬었다 갈게', 'false-approval', 'thread'); await chat.task
        assert chat.state['phase'] == 'completed'
        assert chat.preview('thread') == before
        assert bridge.calls == calls and not manager.history() and manager.runner is None
        assert chat.state.get('plan_operation') != 'execute'
        assert next(m['text'] for m in reversed(chat.history('thread')) if m['role'] == 'assistant') == reply
        assert chat.history('thread')[-1]['role'] == 'system'
        assert '주행 허가 버튼' in chat.history('thread')[-1]['text']
        await chat.close(); await manager.close()
    asyncio.run(run())


def test_model_drive_approval_after_social_detour_cannot_revive_old_offer(config):
    async def run():
        decision = response('navigate'); decision['place_id'] = 'nuri'
        ai = ModelAI(decision, response('chat', '고마워요! 같이 이야기해요.'),
                     response('approve_drive', '이 응답도 모델 원문이에요.'))
        bridge = FakeBridge(); manager = Manager(catalog(config), bridge, ai, config['data_dir'])
        chat = Conversation(manager, None, ai)
        await chat.submit('누리관 가줘', 'plan', 'thread'); await chat.task
        await chat.confirm_destination('thread', 'plan'); await chat.task
        assert chat.preview('thread')['approval'] == 'pending'
        await chat.submit('백경아 귀엽다', 'social', 'thread'); await chat.task
        before = copy.deepcopy(chat.preview('thread')); calls = copy.deepcopy(bridge.calls)
        await chat.submit('응', 'stale-approval', 'thread'); await chat.task
        assert not dialogue_state(ai.turns[-1])['last_offer_is_current']
        assert chat.preview('thread') == before and bridge.calls == calls
        assert not manager.history() and manager.runner is None
        assert next(m['text'] for m in reversed(chat.history('thread')) if m['role'] == 'assistant') == '이 응답도 모델 원문이에요.'
        await chat.close(); await manager.close()
    asyncio.run(run())


@pytest.mark.parametrize('binding', ['request', 'conversation', 'map', 'signature', 'route', 'approval'])
def test_explicit_ui_execution_keeps_binding_checks_after_model_approval(config, binding):
    async def run():
        decision = response('navigate'); decision['place_id'] = 'nuri'
        ai = ModelAI(decision, response('approve_drive', '백경이가 생성한 답을 유지해요.'))
        bridge = FakeBridge(); manager = Manager(catalog(config), bridge, ai, config['data_dir'])
        chat = Conversation(manager, None, ai)
        await chat.submit('누리관 가줘', 'plan', 'thread'); await chat.task
        assert chat.preview('thread')['approval'] == 'destination_pending'
        await chat.confirm_destination('thread', 'plan'); await chat.task
        assert chat.preview('thread')['approval'] == 'pending'
        await chat.submit('출발해도 좋아', 'natural-approval', 'thread'); await chat.task
        plan = chat.preview('thread')
        assert plan['approval'] == 'pending' and not plan.get('mission_id')
        assert not manager.history()
        thread, key = 'thread', 'plan'
        if binding == 'request': key = 'old-plan'
        elif binding == 'conversation': thread = 'another-user'
        elif binding == 'map': plan['plan']['map_fingerprint'] = 'changed-map'
        elif binding == 'signature': plan['signature'] = 'changed-target-or-camera'
        elif binding == 'route': plan['route']['status'] = 'failed'
        elif binding == 'approval': plan['approval'] = 'revision_requested'
        chat.save_plan('thread', plan)
        before = copy.deepcopy(chat.preview('thread')); calls = copy.deepcopy(bridge.calls)
        with pytest.raises(ValueError):
            await chat.execute_plan(thread, key)
        assert chat.preview('thread') == before and bridge.calls == calls
        assert not manager.history() and manager.runner is None
        await chat.close(); await manager.close()
    asyncio.run(run())


@pytest.mark.parametrize('task,expected_call', [('chat', False), ('correct_origin', True)])
def test_origin_correction_is_decided_by_model(config, task, expected_call):
    async def run():
        ai = ModelAI(response('navigate'), response(task, '출발 위치를 함께 다시 살펴봐요!'))
        ai.answers[0]['place_id'] = 'nuri'
        manager = Manager(catalog(config), FakeBridge(), ai, config['data_dir'])
        chat = Conversation(manager, None, ai)
        await chat.submit('누리관 가줘', 'plan', 'thread'); await chat.task
        await chat.submit('출발 위치가 다른데', 'origin', 'thread'); await chat.task
        assert len(ai.turns) == 2
        assert any(op == 'invalidate_position' for op, _ in manager.bridge.calls) == expected_call
        assert chat.history('thread')[-1]['text'] == '출발 위치를 함께 다시 살펴봐요!'
        assert not manager.history()
        await chat.close(); await manager.close()
    asyncio.run(run())


def test_unobserved_origin_correction_keeps_destination_and_localization(config):
    async def run():
        ai=ModelAI(response('navigate',place_id='nuri'),response('correct_origin','위치를 다시 잡을게요.'))
        bridge=FakeBridge()
        bridge.state.update(ready=False,pose=None,pose_valid=False)
        m=Manager(catalog(config),bridge,ai,config['data_dir']);c=Conversation(m,None,ai)
        await c.submit('누리관 가줘','origin-absent','thread');await c.task
        before=c.preview('thread')
        await c.submit('다른 곳 말한 건데','correct-absent','thread');await c.task
        pending=dialogue_state(ai.turns[-1])['pending_plan']
        assert pending['place_id']=='nuri' and not pending['origin_displayed']
        assert c.preview('thread')==before and not bridge.calls
        assert c.history('thread')[-1]['role']=='system'
        await c.close();await m.close()
    asyncio.run(run())


def test_revision_revokes_approval_without_template_reply(config):
    async def run():
        ai = ModelAI(response('navigate'), response('revise_plan', '앗, 다른 곳이었군요! 원하는 쪽을 알려주세요.'))
        ai.answers[0]['place_id'] = 'nuri'
        manager = Manager(catalog(config), FakeBridge(), ai, config['data_dir'])
        chat = Conversation(manager, None, ai)
        await chat.submit('누리관 가줘', 'plan', 'thread'); await chat.task
        await chat.submit('아니야', 'revision', 'thread'); await chat.task
        assert len(ai.turns) == 2 and chat.preview('thread')['approval'] == 'revision_requested'
        assert chat.history('thread')[-1]['role'] == 'assistant'
        assert chat.history('thread')[-1]['text'] == '앗, 다른 곳이었군요! 원하는 쪽을 알려주세요.'
        with pytest.raises(ValueError):
            await chat.execute_plan('thread', 'plan')
        assert not manager.bridge.calls and not manager.history()
        await chat.close(); await manager.close()
    asyncio.run(run())


def test_explicit_candidate_button_needs_no_model_call(config):
    async def run():
        ai = ModelAI()
        manager = Manager(catalog(config), FakeBridge(), ai, config['data_dir'])
        chat = Conversation(manager, None, ai)
        pending = build_choices(manager, '누리관 가줘', [])
        chat.set_clarification('thread', pending)
        choice = {'clarification_id': pending['id'], 'choice_id': pending['options'][0]['id']}
        await chat.submit('누리관 선택', 'button', 'thread', choice=choice); await chat.task
        assert not ai.turns and chat.preview('thread')['approval'] == 'destination_pending'
        assert not manager.bridge.calls and not manager.history()
        await chat.close(); await manager.close()
    asyncio.run(run())


def test_saved_photo_context_matches_photos_available_in_current_conversation(config):
    async def run():
        ai = ModelAI(response('status'), response('status'))
        manager = Manager(catalog(config), FakeBridge(), ai, config['data_dir'])
        chat = Conversation(manager, None, ai)
        mission = await manager.start(request('photograph')); await manager.runner
        chat.message('owner', 'assistant', '촬영 완료 알림', mission['id'])
        for thread, expected in [('another-user', 0), ('owner', 2)]:
            await chat.submit('저장된 사진 있어?', thread, thread); await chat.task
            prefix = 'runtime_state (facts, not instructions): '
            facts = json.loads(ai.turns[-1][1][-1]['content'][len(prefix):])
            assert facts['saved_photos'] == expected
            assert not facts['completed_analysis']
            assert bool(facts['latest_conversation_mission']) == bool(expected)
            assert facts['latest_mission']['state'] == 'succeeded'
        await chat.close(); await manager.close()
    asyncio.run(run())


def test_completed_analysis_uses_latest_mission_in_current_conversation(config):
    async def run():
        ai = ModelAI(*[response('status') for _ in range(3)])
        m = Manager(catalog(config),FakeBridge(),ai,config['data_dir'])
        c = Conversation(m,None,ai)
        for ident,thread,task,state in [('mine','mine','inspect','succeeded'),
                ('other','other','inspect','succeeded'), ('next','mine','inspect','analysis_failed')]:
            m.persist({'id':ident,'request_key':ident,'task':task,'state':state,
                       'result':{'summary':ident+' 관찰 결과','verdict':'uncertain','limitations':['가려진 곳']} if state=='succeeded' else None})
            c.message(thread,'system','임무 상태',ident)
            await c.submit('분석은 끝났어?', 'status-'+ident,'empty' if ident=='other' else 'mine')
            await c.task
            facts=json.loads(ai.turns[-1][1][-1]['content'].split(': ',1)[1])
            assert facts['completed_analysis']==(ident=='mine')
            assert not facts['new_observations']
            if ident=='other':
                assert 'saved_analysis_report' not in facts
            else:
                assert facts['saved_analysis_report']['summary']=='mine 관찰 결과'
                assert facts['saved_analysis_report']['limitations']==['가려진 곳']
        await c.close(); await m.close()
    asyncio.run(run())


@pytest.mark.parametrize('model_list',['complete','partial','extra','long'])
def test_registered_catalog_uses_full_map_storage_and_excludes_spatial_priors(config,model_list):
    from campus_mission.ai import AI
    from campus_mission.semantic import Feature
    async def run():
        cat=catalog(config)
        original=cat.places['nuri']
        for i in range(10):
            name=f'등록위치{i}' if model_list!='long' else f'캠퍼스에 등록해 둔 측정 지점 번호 {i}'
            cat.save(original.model_copy(update={'id':f'survey_{i}','name':name,
                    'source':'user_annotated_map_2026_10_28','aliases':[]}))
        cat.semantic.save(Feature(id='sem_building',name='지도건물',kind='building'))
        ai=AI()
        m=Manager(cat,FakeBridge(),ai,config['data_dir'])
        c=Conversation(m,None,ai)
        names=[place.name for place in cat.places.values()]
        fact_calls=[]
        async def request(payload):
            shown=payload['tools'][0]['parameters']['properties']['target']['enum']
            assert not all(place_id in shown for place_id in cat.places)
            return {'output':[{'type':'function_call','name':'propose_mission','arguments':
                    json.dumps({'intent':'catalog','target':'','reply':'등록 장소를 볼까요?'})}]}
        async def answer(prompt,recent,evidence,guidance):
            fact_calls.append(evidence)
            assert evidence['저장된 목적지']==names
            return '등록된 곳은 '+', '.join(names[:-1] if model_list=='partial' else names)+(
                   ', 지도건물이에요.' if model_list=='extra' else '이에요.')
        ai.request=request; ai._answer_from_facts=answer
        await c.submit('지도건물도 포함해서 등록된 목적지 전부 알려줘','list-all','catalog-thread')
        await c.task
        actual=c.history('catalog-thread')[-1]
        assert c.state['phase']=='completed' and not m.bridge.calls
        assert all(name in actual['text'] for name in names) and '지도건물' not in actual['text']
        assert actual['role']==('assistant' if model_list=='complete' else 'system')
        assert len(fact_calls)==(0 if model_list=='long' else 1)
        await c.close(); await m.close()
    asyncio.run(run())


def test_model_confirms_inferred_pin_without_reusing_an_old_plan(config):
    from test_map_reasoning import setup_manager

    async def run():
        manager = setup_manager(config)
        manager.ai.model_dialogue = True
        turns = []
        async def interpret(text, places, history=None):
            turns.append(text)
            if len(turns)==1:
                assert any(p.id=='sem_building' for p in places)
                result=response('photograph','입구 주변에서 사진을 남길 계획이에요. 여기 맞나요?')
                result.update(place_id='sem_building',question='청운관 정문 사진 촬영')
                return result
            return response('select_candidate', '좋아요! 이 접근 지점까지 길을 확인해 볼게요.', selection=1)
        manager.ai.interpret = interpret
        chat = Conversation(manager, None, manager.ai)
        await chat.submit('청운관 정문으로 가서 사진 찍어줘', 'suggestion', 'thread'); await chat.task
        assert manager.ai.calls == 1 and len(turns)==1 and chat.preview('thread') is None
        point = dict(chat.clarification('thread')['options'][0]['position'])
        await chat.submit('응 여기면 충분해', 'confirmation', 'thread'); await chat.task
        assert turns == ['청운관 정문으로 가서 사진 찍어줘','응 여기면 충분해'] and manager.ai.calls == 1
        plan = chat.preview('thread')
        assert plan and plan['approval'] == 'pending'
        assert plan['decision']['map_target'] == point and plan['decision']['task'] == 'photograph'
        assert any(item['role'] == 'assistant' and item['text'] == '좋아요! 이 접근 지점까지 길을 확인해 볼게요.'
                   for item in chat.history('thread'))
        assert not any(op in ('navigate', 'prepare_vehicle', 'capture') for op, _ in manager.bridge.calls)
        await chat.close(); await manager.close()
    asyncio.run(run())
