import asyncio
import json

import pytest

from campus_mission.ai import AI
from campus_mission.conversation import Conversation
from campus_mission.manager import Manager
from test_mission import FakeBridge, FakeAI, catalog, config


class IntentAI(FakeAI):
    provider = 'ollama'
    def __init__(self):
        self.contexts = []

    async def interpret(self, text, places, history=None):
        self.contexts.append(history)
        return {'task':'photograph' if '사진' in text else 'navigate',
                'place_id':places[0].id,'category':'','nearest':False,
                'question':'','reply':'등록된 장소로 이동하겠습니다.'}


def test_ready_chat_requires_approval_and_reuses_conversation(config, monkeypatch):
    async def scenario():
        order=[]
        async def evict():order.append('unload')
        monkeypatch.setattr('campus_mission.local_ai.evict_models',evict)
        b=FakeBridge();a=IntentAI();m=Manager(catalog(config),b,a,config['data_dir'])
        class Runtime:
            task=None
            state={'phase':'idle'}
            async def prepare(self):
                pytest.fail('Chat must never automatically prepare the vehicle')
        c=Conversation(m,Runtime(),a)
        await c.submit('이동해줘','request-first','thread')
        await c.task
        assert not m.history() and not any(op=='navigate' for op,_ in b.calls)
        await c.confirm_destination('thread','request-first');await c.task
        await c.execute_plan('thread','request-first');await c.task
        assert m.history()[0]['state']=='succeeded'
        assert c.history('thread')[0]['role']=='user'
        before=len(b.calls)
        await c.submit('이동해줘','request-first','thread')
        assert len(b.calls)==before
        with pytest.raises(ValueError):await c.submit('다른 요청','request-first','thread')
        await c.submit('거기로 가서 사진 찍어줘','request-next','thread')
        await c.task
        assert a.contexts[-1] and a.contexts[-1][0]['content']=='이동해줘'
        await c.confirm_destination('thread','request-next');await c.task
        await c.execute_plan('thread','request-next');await c.task
        assert m.history()[0]['task']=='photograph'
        assert len(m.history()[0]['photos'])==2
        assert c.history('different-thread')==[]
        await c.close();await m.close()
    asyncio.run(scenario())


def test_cancel_inference_never_prepares_or_sends_goal(config):
    async def scenario():
        entered=asyncio.Event()
        class SlowAI(IntentAI):
            async def interpret(self,*args,**kwargs):
                entered.set();await asyncio.Event().wait()
        b=FakeBridge();a=SlowAI();m=Manager(catalog(config),b,a,config['data_dir'])
        c=Conversation(m,None,a)
        await c.submit('이동','cancel-test','thread');await entered.wait()
        await c.cancel();await c.task
        assert c.state['phase']=='canceled'
        assert not any(op=='navigate' for op,_ in b.calls)
        assert '취소' in c.history('thread')[-1]['text']
        await c.close();await m.close()
    asyncio.run(scenario())


def test_invalid_intent_cannot_arm(config, monkeypatch):
    async def scenario():
        a=IntentAI()
        async def bad(*args,**kwargs):
            return {'task':'navigate','place_id':'invented','nearest':False,'reply':'이동합니다.'}
        a.interpret=bad;b=FakeBridge();m=Manager(catalog(config),b,a,config['data_dir'])
        class Runtime:
            task=None
            async def prepare(self):pytest.fail('Unknown place must never prepare hardware')
        c=Conversation(m,Runtime(),a)
        await c.submit('미등록 장소','unknown-place','thread');await c.task
        assert c.state['phase']=='failed' and not m.history()
        await c.close();await m.close()
    asyncio.run(scenario())


def test_invalid_action_can_recover_as_a_generated_question_without_motion(config):
    async def run():
        ai = AI()
        question = '지도에서 어느 쪽 건물 입구를 말씀하시는 건가요?'
        async def request(payload):
            if 'tools' in payload:
                args = {'intent':'inspect', 'target':'missing', 'objective':'입구 확인',
                        'reply':'이곳이 맞나요?'}
                return {'output':[{'type':'function_call', 'name':'propose_mission',
                                   'arguments':json.dumps(args)}]}
            return {'output':[{'type':'message','content':[{'type':'output_text',
                                'text':json.dumps({'reply':question})}]}]}
        ai.request = request
        m = Manager(catalog(config), FakeBridge(), ai, config['data_dir'])
        c = Conversation(m, None, ai)
        try:
            await c.submit('가서 입구를 살펴봐 줘', 'ambiguous-door', 'thread')
            await c.task
            last = c.history('thread')[-1]
            assert last['role'] == 'assistant' and last['text'] == question
            assert c.preview('thread') is None and not m.bridge.calls
        finally:
            await c.close()
            await m.close()
    asyncio.run(run())


@pytest.mark.parametrize('failure,expected,attempts', [
    ('invalid_target', '요청의 대상이나 범위를 확실히 정하지 못했어요. 조금만 더 설명해 주세요.', 3),
    ('invalid_json', '모델의 응답 형식을 확인하지 못했어요.', 3),
    ('internal', '요청 처리 상태 · 중단. 새 요청으로 다시 시도할 수 있어요.', 1),
])
def test_intent_failure_displays_only_user_facing_feedback(config, failure, expected, attempts):
    async def run():
        ai = AI()
        calls = []
        async def request(payload):
            calls.append(payload)
            if failure == 'internal':
                raise ValueError('internal service details')
            if failure == 'invalid_json':
                raise json.JSONDecodeError('invalid JSON', '', 0)
            args = {'intent': 'inspect', 'target': 'unknown', 'objective': '누리관 현장 확인',
                    'reply': '지도에 표시한 누리관이 맞나요?'}
            return {'output': [{'type': 'function_call', 'name': 'propose_mission',
                                'arguments': json.dumps(args)}]}
        ai.request = request
        manager = Manager(catalog(config), FakeBridge(), ai, config['data_dir'])
        chat = Conversation(manager, None, ai)
        try:
            await chat.submit('누리관을 확인해줘', 'inspect', 'thread')
            await chat.task
            assert len(calls) == attempts
            notice = chat.history('thread')[-1]
            assert notice['role'] == 'system' and notice['text'] == expected
            assert chat.state['phase'] == 'failed' and chat.state['message'] == expected
            assert not chat.preview('thread') and not manager.history() and not manager.bridge.calls
        finally:
            await chat.close()
            await manager.close()
    asyncio.run(run())


def test_http_chat_acceptance_progress_and_persistent_result(config,monkeypatch):
    import time
    from fastapi.testclient import TestClient
    from campus_mission.app import create_app
    catalog(config)
    b=FakeBridge();a=IntentAI()
    async def evict():pass
    monkeypatch.setattr('campus_mission.local_ai.evict_models',evict)
    app=create_app(config,bridge=b,ai=a)
    class Runtime:
        task=None
        state={'phase':'idle'}
        def snapshot(self):return self.state
        async def prepare(self):self.state={'phase':'ready'}
        async def close(self):pass
    with TestClient(app) as client:
        app.state.runtime=Runtime();app.state.conversation.runtime=app.state.runtime
        headers={'Authorization':'Bearer test-secret'}
        payload={'text':'누리관으로 가줘','request_key':'http-local-chat','conversation_id':'http-test'}
        r=client.post('/api/requests',json=payload,headers=headers)
        assert r.status_code==200 and r.json()['accepted']
        for _ in range(50):
            state=client.get('/api/state',headers=headers).json()
            if not state['chat']['busy']:break
            time.sleep(.1)
        assert not state['history'] and not any(op=='navigate' for op,_ in b.calls)
        approval={'conversation_id':'http-test','request_key':'http-local-chat'}
        def visible_plan():
            return client.get('/api/chat?conversation_id=http-test',headers=headers).json()['preview']
        approval['review_id']=visible_plan()['review_id']
        assert client.post('/api/plans/execute',json=approval,headers=headers).status_code==400
        assert client.post('/api/plans/confirm-destination',json=approval,headers=headers).json()['accepted']
        for _ in range(50):
            if not client.get('/api/state',headers=headers).json()['chat']['busy']:break
            time.sleep(.1)
        assert client.post('/api/plans/execute',json=approval,headers=headers).status_code==409
        assert not any(op=='navigate' for op,_ in b.calls)
        approval['review_id']=visible_plan()['review_id']
        assert client.post('/api/plans/execute',json=approval,headers=headers).json()['accepted']
        for _ in range(50):
            state=client.get('/api/state',headers=headers).json()
            if not state['chat']['busy']:break
            time.sleep(.1)
        assert state['history'][0]['state']=='succeeded'
        chat=client.get('/api/chat?conversation_id=http-test',headers=headers).json()
        assert chat['messages'][0]['text']==payload['text']
        assert any(m['mission_id'] for m in chat['messages'])
        count=len(b.calls)
        assert client.post('/api/requests',json=payload,headers=headers).json()['accepted']
        assert len(b.calls)==count


@pytest.mark.parametrize('task,text,reply', [
    ('chat','안녕','안녕하세요! 무엇을 도와드릴까요?'),
    ('chat','누리관에 갈 수 있어?','네, 누리관으로 이동할 수 있어요.'),
    ('chat','커피를 사다줘','물건을 구매할 수는 없지만 카페 앞 상황은 확인할 수 있어요.'),
    ('clarify','그 입구로 가줘','어느 건물의 입구를 말씀하시나요?'),
])
def test_dialogue_and_questions_never_prepare_or_create_missions(config,task,text,reply):
    async def scenario():
        class DialogueAI(IntentAI):
            async def interpret(self,*args,**kwargs):
                return dict(task=task,place_id='',category='',nearest=False,question='',reply=reply)
        class Runtime:
            task=None
            async def prepare(self):pytest.fail('Conversation must not arm or start navigation')
        b=FakeBridge();a=DialogueAI();m=Manager(catalog(config),b,a,config['data_dir'])
        c=Conversation(m,Runtime(),a)
        await c.submit(text,'dialogue-only','thread');await c.task
        assert c.state['phase']=='completed'
        from campus_mission.voice import speak
        assert c.history('thread')[-1]['text']==speak(reply)
        assert not m.history()
        assert not any(op in ('navigate','arm','prepare') for op,_ in b.calls)
        await c.close();await m.close()
    asyncio.run(scenario())


@pytest.mark.parametrize('task,photo_count',[('navigate',0),('photograph',2)])
def test_simple_missions_do_not_run_vision_model(config,monkeypatch,task,photo_count):
    async def scenario():
        class SimpleAI(IntentAI):
            async def interpret(self,text,places,history=None):
                return dict(task=task,place_id=places[0].id,category='',nearest=False,
                            question='',reply='요청하신 일을 시작하겠습니다.')
            async def analyze(self,*args):pytest.fail('VLM was not requested')
        async def evict():pass
        monkeypatch.setattr('campus_mission.local_ai.evict_models',evict)
        b=FakeBridge();a=SimpleAI();m=Manager(catalog(config),b,a,config['data_dir'])
        c=Conversation(m,None,a)
        await c.submit('누리관으로 가줘','simple-mission','thread');await c.task
        assert not m.history()
        await c.confirm_destination('thread','simple-mission');await c.task
        await c.execute_plan('thread','simple-mission');await c.task
        result=m.history()[0]
        assert result['state']=='succeeded'
        assert len(result['photos'])==photo_count
        assert len([op for op,_ in b.calls if op=='capture'])==photo_count
        await c.close();await m.close()
    asyncio.run(scenario())


def test_status_uses_executor_record_instead_of_model_completion_claim(config):
    async def scenario():
        class StatusAI(IntentAI):
            async def interpret(self,*args,**kwargs):
                return dict(task='status',place_id='',category='',nearest=False,
                            question='',reply='누리관에 도착했고 사진을 찍었습니다.')
        b=FakeBridge();a=StatusAI();m=Manager(catalog(config),b,a,config['data_dir'])
        c=Conversation(m,None,a)
        await c.submit('도착했어?','status-empty','thread');await c.task
        assert '아직 수행한 임무 기록이 없어요' in c.history('thread')[-1]['text']
        assert '도착했고' not in c.history('thread')[-1]['text']
        m.persist({'id':'failed','request_key':'failed','state':'failed',
                   'message':'경로를 찾지 못했어요.','photos':[]})
        await c.submit('사진 찍었어?','status-failed','thread');await c.task
        assert '경로를 찾지 못했어요' in c.history('thread')[-1]['text']
        assert '사진을 찍었습니다' not in c.history('thread')[-1]['text']
        assert not any(op=='navigate' for op,_ in b.calls)
        await c.close();await m.close()
    asyncio.run(scenario())


def test_unready_request_publishes_plan_without_preparing_and_explicit_execution(config,monkeypatch):
    async def scenario():
        async def route(catalog,start,stops,**kwargs):
            return {'status':'planned','legs':[{'stop':1,'path':[start,stops[0]['pose']],'length_m':2.}], 'static_only':True}
        async def evict():pass
        monkeypatch.setattr('campus_mission.plan_preview.static_route',route)
        monkeypatch.setattr('campus_mission.local_ai.evict_models',evict)
        b=FakeBridge();b.state.update(ready=False,map_match=True)
        a=IntentAI();m=Manager(catalog(config),b,a,config['data_dir'])
        class Runtime:
            task=None
            state={'phase':'idle'}
            calls=0
            async def prepare(self, arm=True):
                assert arm is False
                self.calls+=1
                b.state.update(ready=True,map_match=True)
                self.state={'phase':'ready'}
        c=Conversation(m,Runtime(),a)
        await c.submit('사진 찍어줘','plan-unready','thread')
        await c.task
        p=c.preview('thread')
        assert p['route']['status']=='awaiting_destination' and p['start_source']=='unknown'
        assert not m.history() and not b.calls
        assert '이동·촬영하지 않았어요' in c.history('thread')[-1]['text']
        assert c.runtime.calls==0  # A destination alone does not prepare or arm.
        with pytest.raises(ValueError):await c.execute_plan('thread','stale-plan-key')
        await c.confirm_destination('thread','plan-unready');await c.task
        await c.execute_plan('thread','plan-unready');await c.task
        assert m.history()[0]['state']=='succeeded'
        assert c.runtime.calls==1
        with pytest.raises(ValueError):await c.execute_plan('thread','plan-unready')
        await c.close();await m.close()
    asyncio.run(scenario())


def test_destinations_visible_before_route_finishes_and_cancel_has_no_hardware_calls(config,monkeypatch):
    monkeypatch.setenv('CAMPUS_PLAN_TEST_ORIGIN','0,0,0')
    async def scenario():
        entered=asyncio.Event()
        async def route(*args,**kwargs):
            entered.set();await asyncio.Event().wait()
        async def evict():pass
        monkeypatch.setattr('campus_mission.plan_preview.static_route',route)
        monkeypatch.setattr('campus_mission.local_ai.evict_models',evict)
        b=FakeBridge();b.mode='preview';b.state.update(ready=False,map_match=True)
        a=IntentAI();m=Manager(catalog(config),b,a,config['data_dir']);c=Conversation(m,None,a)
        await c.submit('누리관 사진','cancel-plan','thread');await c.task
        assert not entered.is_set() and not b.calls
        await c.confirm_destination('thread','cancel-plan')
        await asyncio.wait_for(entered.wait(),5)
        assert c.preview('thread')['plan']['stops'] and c.preview('thread')['route']['status']=='planning'
        await c.cancel();await c.task
        assert c.preview('thread')['route']['status']=='canceled'
        assert not b.calls and not m.history()
        await c.close();await m.close()
    asyncio.run(scenario())


def test_previous_photo_analysis_is_conversation_scoped_and_does_not_move(config):
    async def scenario():
        class PhotoAI(IntentAI):
            model_dialogue=True
            async def interpret(self,*args,**kwargs):
                return {'task':'analyze_last','place_id':'','category':'','nearest':False,
                        'question':'','selection':None,'reply':'이 대화에 저장한 사진을 살펴볼게요!'}
            async def analyze(self,question,name,photos):
                assert photos[0]['jpeg']=='aW1hZ2U='
                return {'summary':'표지판 일부만 보입니다.'}
        b=FakeBridge();a=PhotoAI();m=Manager(catalog(config),b,a,config['data_dir']);c=Conversation(m,None,a)
        (m.root/'previous.jpg').write_bytes(b'image')
        m.persist({'id':'old','request_key':'old','state':'succeeded','message':'촬영 완료',
                   'photos':[{'file':'previous.jpg','stamp':1,'pose':{}}]})
        c.message('other','assistant','사진 저장','old')
        await c.submit('그 사진에서 뭐가 보여?','no-cross-thread','thread');await c.task
        assert '사진이 아직 없어요' in c.history('thread')[-1]['text']
        assert c.history('thread')[-1]['role']=='system'
        c.message('thread','assistant','사진 저장','old')
        # The linked photo predates both the visible page and the recent
        # vehicle-wide history. It must remain available to this thread.
        for i in range(82): c.message('thread','user',f'대화 {i}')
        for i in range(42):
            m.persist({'id':f'newer-{i}','request_key':f'newer-{i}','state':'succeeded','message':'도착'})
        await c.submit('그 사진을 분석해줘','analyze-existing','thread');await c.task
        messages=c.history('thread')
        assert messages[-1]['role']=='assistant' and messages[-1]['text']=='표지판 일부만 보입니다.'
        assert messages[-1]['mission_id']=='old'
        assert messages[-2]['role']=='system' and messages[-2]['mission_id']=='old'
        assert messages[-2]['text']=='저장 사진을 기준으로 분석했습니다. 현재 현장을 새로 확인한 결과는 아닙니다.'
        assert not any(item['text']=='표지판 일부만 보입니다.' for item in c.history('other'))
        assert not b.calls
        await c.close();await m.close()
    asyncio.run(scenario())


def test_saved_target_survives_intervening_dialogue(config,monkeypatch):
    async def scenario():
        b=FakeBridge();b.state.update(ready=False,map_match=False)
        a=IntentAI();m=Manager(catalog(config),b,a,config['data_dir']);c=Conversation(m,None,a)
        from campus_mission.plan_preview import planning_signature
        c.save_plan('thread',{'request_key':'previous-plan','request':'누리관 확인해줘',
            'signature':planning_signature(m.catalog), 'plan':{'target_name':'누리관','map_fingerprint':m.catalog.fingerprint},
            'route':{'status':'planned','legs':[]}})
        for _ in range(8):
            c.message('thread','user','사진 찍었어?');c.message('thread','assistant','아직 촬영 전입니다.')
        class ContextAI(IntentAI):
            async def interpret(self,text,places,history=None):
                assert '마지막으로 계획한 대상: 누리관' in history[-1]['content']
                return {'task':'clarify','reply':'누리관 입구를 말씀하시나요?'}
        c.ai=ContextAI()
        await c.submit('거기 다시 확인해줘','remember-target','thread');await c.task
        assert c.state['phase']=='completed' and not b.calls
        await c.close();await m.close()
    asyncio.run(scenario())


def test_field_main_gate_request_requires_model_and_never_arms_when_unavailable(config):
    from campus_mission.ai import AI
    async def run():
        cat=catalog(config);cat.places['nuri'].note='정문'
        ai=AI();bridge=FakeBridge();m=Manager(cat,bridge,ai,config['data_dir'])
        async def unavailable(*args,**kwargs):
            raise RuntimeError('별도 주행·매핑 노드가 남아 있어 AI와 동시 실행하지 않았습니다.')
        ai._interpret=unavailable
        c=Conversation(m,None,ai)
        await c.submit('지금 누리관정문쪽으로 가줄수있어?','field-main-gate','thread');await c.task
        p=c.preview('thread')
        assert c.state['phase']=='failed' and p is None
        assert c.history('thread')[-1]['role']=='system'
        assert not m.history() and not any(op=='navigate' for op,_ in bridge.calls)
        await c.close();await m.close()
    asyncio.run(run())
