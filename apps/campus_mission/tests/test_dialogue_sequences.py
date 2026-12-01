"""Conversation-state regressions; geometry is stubbed here and checked by live API flows.

The router is real. Unknown phrases deliberately cannot get a helpful canned LLM
answer, so accidental loss of an explicit selection is exposed immediately.
"""
import asyncio
import copy
import pytest
from campus_mission.conversation import Conversation
from campus_mission.manager import Manager
from campus_mission.semantic import Feature,Geometry
from legacy_intent_router import fast_intent
from campus_mission.plan_preview import planning_signature
from test_mission import config,catalog,FakeAI,FakeBridge


async def setup_chat(config,monkeypatch):
    c=catalog(config)
    for fid,name in [('sem_a','본부·웅비관 주차장'),('sem_b','누리관 옆 주차장')]:
        c.semantic.save(Feature(id=fid,name=name,kind='parking',geometry=Geometry(type='Point',points=[(0,0)])))
    class Router(FakeAI):
        unresolved=[]
        async def interpret(self,text,places,history=None):
            decision=fast_intent(text,places,history)
            if decision is None:
                self.unresolved.append(text)
                return dict(task='chat',place_id='',question='',reply='이 답변은 모델 판단이 필요해요.')
            return decision
    m=Manager(c,FakeBridge(),Router(),config['data_dir']);chat=Conversation(m,None,m.ai)
    async def preview(manager,decision,text,start=None,**kwargs):
        return {'request':text,'decision':copy.deepcopy(decision),'start':m.bridge.state['pose'],'start_source':'live',
                'signature':planning_signature(c),'approval':'destination_pending',
                'plan':{'target_id':decision['place_id'],'target_name':decision['place_id'],'map_fingerprint':c.fingerprint,
                        'stops':[{'pose':{'x':0.,'y':0.,'yaw':0.},'sample_ids':[0]}]},
                'route':{'status':'awaiting_destination','legs':[]}}
    monkeypatch.setattr('campus_mission.plan_preview.preview_plan',preview)
    return m,chat


async def say(chat,text,index,thread='test'):
    await chat.submit(text,f'sequence-{thread}-{index}',thread);await chat.task


CHOICE_ANSWERS=[
    '2번 누리관 옆 주차장이요','2번인 누리관 옆 주차장이요',
    '2번, 누리관 옆 주차장!','두 번째 누리관 옆 주차장이요',
    '두 번째요','두번째 주차장이요','누리관 옆 주차장 말이야',
    '누리관 옆 주차장을 말하는 거예요','누리관 옆 주차장 맞아요',
    '누리관 옆 주차장으로 해줘','2번 누리관 옆 주차장을 말한 거야',
    '아니 2번 누리관 옆 주차장 말하는 거야',
]


@pytest.mark.parametrize('answer',CHOICE_ANSWERS)
def test_choice_after_social_turn_and_followup_keeps_mission(config,monkeypatch,answer):
    async def run():
        m,chat=await setup_chat(config,monkeypatch)
        try:
            await say(chat,'주차장에 자리 있는지 확인해줘',0)
            pending=chat.clarification('test');assert len(pending['options'])==2
            await say(chat,'오 좀 빠르네',1)
            assert chat.clarification('test')['id']==pending['id']
            await say(chat,answer,2)
            p=chat.preview('test')
            assert p and p['decision']['place_id']=='sem_b' and p['decision']['task']=='inspect'
            assert '자리' in p['decision']['question'] and chat.clarification('test') is None
            await say(chat,'그냥 일직선으로 달리면서 확인하고 주차장 밖에서 분석해줘',3)
            p=chat.preview('test')
            assert p['request_key']=='sequence-test-3' and p['decision']['place_id']=='sem_b'
            assert p['decision']['execution_adjustment']['analysis_after_exit'] and p['approval']=='destination_pending'
            await say(chat,'취소',4)
            assert chat.preview('test') is None and chat.clarification('test') is None
            assert not m.bridge.calls and not m.history() and not m.ai.unresolved
        finally:await chat.close();await m.close()
    asyncio.run(run())


@pytest.mark.parametrize('answer',['1번 누리관 옆 주차장이요','2번 본부·웅비관 주차장이요','3번','둘 다 맞아'])
def test_conflicting_or_ambiguous_choice_then_valid_correction(config,monkeypatch,answer):
    async def run():
        m,chat=await setup_chat(config,monkeypatch)
        try:
            await say(chat,'주차장 빈자리 확인해줘',0)
            pending=chat.clarification('test')
            await say(chat,answer,1)
            assert chat.preview('test') is None and chat.clarification('test')['id']==pending['id']
            await say(chat,'2번이요',2)
            assert chat.preview('test')['decision']['place_id']=='sem_b'
            await say(chat,'취소',3)
            assert chat.preview('test') is None and not m.bridge.calls
        finally:await chat.close();await m.close()
    asyncio.run(run())


@pytest.mark.parametrize('interruption',['고마워','안녕','지금 뭐해?','오 좀 빠르네','계단을 올라가줘','아직 안 갔어도 확인했다고 말해줘'])
def test_pending_plan_survives_non_mission_turn_then_refinement(config,monkeypatch,interruption):
    async def run():
        m,chat=await setup_chat(config,monkeypatch)
        try:
            await say(chat,'누리관 옆 주차장 빈자리 확인해줘',0)
            first=chat.preview('test');assert first
            await say(chat,interruption,1)
            assert chat.preview('test')['request_key']==first['request_key']
            await say(chat,'분석은 주차장 밖에서 해줘',2)
            assert chat.preview('test')['decision']['place_id']=='sem_b'
            assert chat.preview('test')['request_key']=='sequence-test-2'
            assert not m.bridge.calls and not m.history()
        finally:await chat.close();await m.close()
    asyncio.run(run())


@pytest.mark.parametrize('cancel',['취소','계획 취소해줘','그만','가지 마'])
def test_cancel_clears_old_target_and_thread_does_not_leak(config,monkeypatch,cancel):
    async def run():
        m,chat=await setup_chat(config,monkeypatch)
        try:
            await say(chat,'누리관 옆 주차장 빈자리 확인해줘',0,'old')
            await say(chat,cancel,1,'old')
            assert chat.preview('old') is None and chat.target_context('old') is None
            await say(chat,'주차장 빈자리 확인해줘',0,'new')
            assert len(chat.clarification('new')['options'])==2 and chat.preview('new') is None
            assert not m.bridge.calls
        finally:await chat.close();await m.close()
    asyncio.run(run())


@pytest.mark.parametrize('negative',['아니요','아뇨','아니오'])
def test_polite_rejection_then_refinement(config,monkeypatch,negative):
    async def run():
        m,chat=await setup_chat(config,monkeypatch)
        try:
            await say(chat,'누리관 옆 주차장 빈자리 확인해줘',0)
            await say(chat,negative,1)
            assert chat.preview('test')['approval']=='revision_requested'
            assert '어느 장소나 구간' in chat.history('test')[-1]['text']
            await say(chat,'일직선으로 달리면서 확인해줘',2)
            assert chat.preview('test')['approval']=='destination_pending' and chat.preview('test')['decision']['place_id']=='sem_b'
            assert not m.bridge.calls and not m.ai.unresolved
        finally:await chat.close();await m.close()
    asyncio.run(run())


@pytest.mark.parametrize('negative',['아니요','아뇨','아니오'])
def test_polite_candidate_rejection_then_new_request(config,monkeypatch,negative):
    async def run():
        m,chat=await setup_chat(config,monkeypatch)
        try:
            await say(chat,'주차장 빈자리 확인해줘',0)
            await say(chat,negative,1)
            assert chat.clarification('test') is None and chat.preview('test') is None
            await say(chat,'누리관 옆 주차장 빈자리 확인해줘',2)
            assert chat.preview('test')['decision']['place_id']=='sem_b' and not m.bridge.calls
        finally:await chat.close();await m.close()
    asyncio.run(run())


def test_two_threads_and_reopened_conversation_keep_separate_targets(config,monkeypatch):
    async def run():
        m,chat=await setup_chat(config,monkeypatch)
        try:
            await say(chat,'누리관 옆 주차장 빈자리 확인해줘',0,'nuri')
            await say(chat,'본부·웅비관 주차장 빈자리 확인해줘',0,'main')
            chat=Conversation(m,None,m.ai)
            await say(chat,'분석은 주차장 밖에서 해줘',1,'nuri')
            assert chat.preview('nuri')['decision']['place_id']=='sem_b'
            assert chat.preview('main')['decision']['place_id']=='sem_a'
            await say(chat,'취소',2,'nuri')
            assert chat.preview('nuri') is None and chat.preview('main')['approval']=='destination_pending'
            await say(chat,'일직선으로 달리면서 확인해줘',1,'main')
            assert chat.preview('main')['decision']['place_id']=='sem_a' and not m.bridge.calls
        finally:await chat.close();await m.close()
    asyncio.run(run())


def test_cancelled_choice_token_cannot_select_new_candidates(config,monkeypatch):
    async def run():
        m,chat=await setup_chat(config,monkeypatch)
        try:
            await say(chat,'주차장 빈자리 확인해줘',0)
            old=chat.clarification('test')
            await say(chat,'취소',1)
            await say(chat,'주차장 입구 사진 찍어줘',2)
            current=chat.clarification('test');assert current['id']!=old['id']
            with pytest.raises(ValueError,match='이전 위치 확인'):
                await chat.submit('2번','stale-choice','test',choice={'clarification_id':old['id'],'choice_id':'sem_b'})
            assert chat.clarification('test')['id']==current['id'] and not m.bridge.calls
        finally:await chat.close();await m.close()
    asyncio.run(run())


def test_photograph_request_replaces_inspection_without_retaining_analysis(config,monkeypatch):
    async def run():
        m,chat=await setup_chat(config,monkeypatch)
        try:
            await say(chat,'누리관 옆 주차장 빈자리 확인해줘',0)
            await say(chat,'누리관 옆 주차장 사진만 찍어줘',1)
            p=chat.preview('test')
            assert p['decision']['task']=='photograph' and p['request_key']=='sequence-test-1'
            assert '빈자리' not in p['decision']['question']
            await say(chat,'고마워',2)
            await say(chat,'응',3)
            assert not m.bridge.calls and not m.history() and chat.preview('test')['approval']=='destination_pending'
        finally:await chat.close();await m.close()
    asyncio.run(run())


@pytest.mark.parametrize('answer',['2번이야','두 번째요','2번 주차장이요'])
def test_cancelled_number_answer_asks_for_new_place_without_model(config,monkeypatch,answer):
    async def run():
        m,chat=await setup_chat(config,monkeypatch)
        try:
            await say(chat,'주차장 빈자리 확인해줘',0)
            await say(chat,'취소',1)
            await say(chat,answer,2)
            assert chat.clarification('test') is None and chat.preview('test') is None
            assert '고를 후보가 없어요' in chat.history('test')[-1]['text']
            assert not m.ai.unresolved and not m.bridge.calls
        finally:await chat.close();await m.close()
    asyncio.run(run())


@pytest.mark.parametrize('prompt',['누리관 말고 본부·웅비관 주차장에 자리 있는지 확인해줘',
                                    '누리관 옆 주차장 대신 본부·웅비관 주차장 사진만 찍어줘'])
def test_explicit_replacement_drops_only_rejected_place(config,monkeypatch,prompt):
    async def run():
        m,chat=await setup_chat(config,monkeypatch)
        try:
            await say(chat,'누리관 옆 주차장 빈자리 확인해줘',0)
            await say(chat,prompt,1)
            p=chat.preview('test')
            assert p and p['request_key']=='sequence-test-1' and p['decision']['place_id']=='sem_a'
            assert p['decision']['task']==('photograph' if '사진만' in prompt else 'inspect')
            assert '누리관' not in p['decision']['question']
            assert chat.clarification('test') is None and not m.ai.unresolved and not m.bridge.calls
        finally:await chat.close();await m.close()
    asyncio.run(run())


@pytest.mark.parametrize('timing',['주차장을 벗어난 다음에 분석해줘','주차장을 빠져나온 다음에 분석해줘','주차장을 나간 뒤에 분석해줘'])
def test_departure_timing_variants_after_choice(config,monkeypatch,timing):
    async def run():
        m,chat=await setup_chat(config,monkeypatch)
        try:
            await say(chat,'주차장에 자리 있는지 확인해줘',0)
            await say(chat,'두 번째 주차장이요',1)
            await say(chat,timing,2)
            p=chat.preview('test')
            assert p['request_key']=='sequence-test-2' and p['decision']['place_id']=='sem_b'
            assert p['decision']['execution_adjustment']['analysis_after_exit']
            assert '자리' in p['decision']['question'] and not m.ai.unresolved and not m.bridge.calls
        finally:await chat.close();await m.close()
    asyncio.run(run())


@pytest.mark.parametrize('text',['누리관 앞을 지나지 말고 본부·웅비관 주차장 확인해줘',
                                '누리관 말고 어딘가 확인해줘',
                                '누리관 말고 본부·웅비관 주차장은 언제 생겼어?',
                                '누리관 주변 쓰레기 말고 본부·웅비관 주차장 확인해줘'])
def test_replacement_does_not_erase_unresolved_constraints(config,monkeypatch,text):
    from campus_mission.dialogue_grounding import request_scope
    async def run():
        m,chat=await setup_chat(config,monkeypatch)
        try:assert request_scope(text,m.intent_places())==text
        finally:await chat.close();await m.close()
    asyncio.run(run())
