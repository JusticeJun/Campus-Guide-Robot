import asyncio
import pytest
from campus_mission.conversation import Conversation
from campus_mission.manager import Manager
from campus_mission.semantic import Feature,Geometry
from campus_mission.place_clarification import build_choices,selection,confirmed_decision
from campus_mission.voice import speak
from test_mission import config,catalog,FakeAI,FakeBridge


@pytest.mark.parametrize('original,intervening,expected',[
    ('파라다이스 카페가 지금 영업 중인지 확인해줄 수 있어?',None,True),
    ('파라다이스 카페 영업 중인지 내가 확인할게',None,False),
    ('파라다이스 카페 영업 중인지 확인해 달라는 문장을 영어로 번역해줘',None,False),
    ('파라다이스 카페 주차장에 자리가 있는지 확인해줘',None,False),
    ('파라다이스 카페가 영업 중인지 확인해줘','그 요청 취소할게',False),
])
def test_location_choice_recovers_only_the_reviewed_inspection(original,intervening,expected):
    from types import SimpleNamespace
    from campus_mission.place_clarification import choice_objective
    places=[SimpleNamespace(id='cafe',name='파라다이스카페',aliases=[]),
            SimpleNamespace(id='parking',name='파라다이스 카페 주차장',aliases=[])]
    manager=SimpleNamespace(intent_places=lambda:places)
    place_reply='아니 방금 거기 맞아 파라다이스 카페'
    history=[{'role':'user','content':original},
             {'role':'assistant','content':'목적지를 확인해 주세요.'},
             {'role':'user','content':'아니요, 수정할게요.'},
             {'role':'system','content':'알겠어요, 이 계획으로는 출발하지 않을게요. 어느 장소나 구간이 달랐나요?'}]
    if intervening:
        history.append({'role':'user','content':intervening})
    history.append({'role':'user','content':place_reply})
    selected={'id':'cafe','name':'파라다이스카페'}
    assert choice_objective(manager,place_reply,'inspect',selected,history)==(original if expected else place_reply)
    assert choice_objective(manager,place_reply,'inspect',selected,history[:2])==place_reply
    assert choice_objective(manager,place_reply,'navigate',selected,history)==place_reply


class ClarifyAI(FakeAI):
    def __init__(self):self.calls=0
    async def interpret(self,*args,**kwargs):
        self.calls+=1
        return dict(task='clarify',place_id='',category='',nearest=False,question='',reply='어느 주차장인가요?')


@pytest.mark.parametrize('text,expected',[
    ('2번 누리관 옆 주차장을 말한 거야','nuri'),
    ('누리관 옆 주차장','nuri'),
    ('누리관 옆 주차장 맞아요','nuri'),
    ('1번 누리관 옆 주차장을 말한 거야','ambiguous'),
    ('2번 본부·웅비관 주차장','ambiguous'),
    ('누리관 옆 주차장 말고 본부·웅비관 주차장',None),
    ('누리관 옆 주차장은 언제 생겼어?',None),
    ('2번 누리관 옆 주차장은 아니야',None),
])
def test_displayed_number_and_name_answer(text,expected):
    pending={'options':[{'id':'main','number':1,'name':'본부·웅비관 주차장'},
                        {'id':'nuri','number':2,'name':'누리관 옆 주차장'}]}
    assert selection(pending,text)==expected


def manager(config):
    c=catalog(config)
    for i in (1,2):
        c.semantic.save(Feature(id=f'sem_park_{i}',name=f'주차장 {i}',kind='parking',
                               geometry=Geometry(type='Point',points=[(i,i)])))
    return Manager(c,FakeBridge(),ClarifyAI(),config['data_dir'])


def test_choice_preserves_original_vacancy_and_does_not_verify_draft(config):
    async def run():
        m=manager(config);c=Conversation(m,None,m.ai)
        await c.submit('주차장에 자리 있는지 확인해줘','choice-first','thread');await c.task
        pending=c.clarification('thread')
        assert len(pending['options'])==2 and all(o['approximate'] for o in pending['options'])
        assert c.preview('thread') is None and not m.bridge.calls
        await c.submit('응','choice-vague','thread');await c.task
        assert c.clarification('thread')['id']==pending['id'] and not m.bridge.calls
        # Reconstruct conversation to prove reload persistence.
        c=Conversation(m,None,m.ai)
        await c.submit('1번이야','choice-confirm','thread');await c.task
        assert m.ai.calls==1 and c.clarification('thread') is None
        reply=c.history('thread')[-1]['text']
        assert '주차장 1' in reply and '빈자리' in reply and '위치를 아직 확신할 수 없어서' in reply
        assert not m.bridge.calls and not m.history()
        assert all(f.status=='draft' for f in m.catalog.semantic.features())
        await c.close();await m.close()
    asyncio.run(run())


def test_explicit_choices_are_scoped_to_conversation_and_version(config):
    async def run():
        m=manager(config);c=Conversation(m,None,m.ai)
        await c.submit('주차장에 자리 있어?','choice-init','a');await c.task
        p=c.clarification('a');choice={'clarification_id':p['id'],'choice_id':p['options'][0]['id']}
        with pytest.raises(ValueError):await c.submit('1번','choice-wrong-thread','b',choice=choice)
        with pytest.raises(ValueError):selection(p,'',dict(choice,choice_id='invented'))
        f=m.catalog.semantic.features()[0];m.catalog.semantic.save(f)
        with pytest.raises(ValueError,match='지도 정보가 바뀌었어요'):confirmed_decision(m,p,choice['choice_id'])
        assert not m.bridge.calls
        await c.close();await m.close()
    asyncio.run(run())


def test_reject_or_new_topic_drops_old_choices(config):
    async def run():
        m=manager(config);c=Conversation(m,None,m.ai)
        await c.submit('주차장 확인해줘','choice-start','a');await c.task
        await c.submit('둘 다 아니야','choice-reject','a');await c.task
        assert c.clarification('a') is None and not m.bridge.calls
        await c.close();await m.close()
    asyncio.run(run())


def test_no_geometry_never_invents_pin_and_left_door_keeps_blockage(config):
    async def run():
        m=manager(config)
        m.catalog.semantic.save(Feature(id='sem_nuri',name='누리관',kind='building'))
        m.catalog.semantic.save(Feature(id='sem_door',name='누리관 광장 연결 출입구',kind='entrance',parent_id='sem_nuri'))
        p=build_choices(m,'누리관 왼쪽문이 봉쇄되어있냐',[])
        assert len(p['options'])==1 and p['options'][0]['position'] is None
        d=confirmed_decision(m,p,selection(p,'맞아'))
        assert d['task']=='inspect' and '봉쇄' in d['question'] and '왼쪽' not in d['question']
        await m.close()
    asyncio.run(run())


@pytest.mark.parametrize('prompt,task',[('주차장으로 가줘','navigate'),('주차장에서 사진 찍어줘','photograph'),('주차장에 자리 있어?','inspect'),('주차장에 주차 가능한지 확인해줘','inspect')])
def test_selection_preserves_requested_action(config,prompt,task):
    async def run():
        m=manager(config);p=build_choices(m,prompt,[])
        assert confirmed_decision(m,p,p['options'][0]['id'])['task']==task
        await m.close()
    asyncio.run(run())


def test_voice_preserves_uncertainty_negation_quotes_and_urls():
    text='아직 이동하지 않았습니다. 사진이 없습니다. 현재 위치가 아닙니다. "촬영했습니다." https://example.com/입니다'
    out=speak(text)
    assert out=='아직 이동하지 않았어요. 사진이 없어요. 현재 위치가 아니에요. "촬영했습니다." https://example.com/입니다'
    assert speak('결과입니다. 주행 전입니다.')=='결과예요. 주행 전이에요.'


def test_corrected_objective_drops_rejected_vacancy():
    from campus_mission.dialogue_grounding import request_scope
    result=request_scope('거기는 맞는데 빈자리 말고 입구가 막혔는지 봐줘')
    assert '빈자리' not in result and '입구가 막혔는지' in result


def test_selected_target_survives_blocked_plan_for_followup(config):
    async def run():
        m=manager(config);c=Conversation(m,None,m.ai)
        await c.submit('주차장에 자리 있어?','context-start','thread');await c.task
        await c.submit('1번','context-select','thread');await c.task
        async def followup(text,places,history):
            assert '사용자가 지정한 대상: 주차장 1' in history[-1]['content']
            assert '관측 근거가 아닙니다' in history[-1]['content']
            return dict(task='chat',place_id='',category='',nearest=False,question='',reply='아직 가보지 않았어요.')
        m.ai.interpret=followup
        await c.submit('거기는 지금 어떤 상태야?','context-followup','thread');await c.task
        assert c.state['phase']=='completed' and '아직 가보지 않았어요' in c.history('thread')[-1]['text']
        assert not m.bridge.calls
        await c.close();await m.close()
    asyncio.run(run())


def test_casual_chat_keeps_pending_location_choices(config):
    async def run():
        m=manager(config);c=Conversation(m,None,m.ai)
        await c.submit('주차장에 자리 있어?','pending-start','thread');await c.task
        pending=c.clarification('thread')
        async def casual(*args,**kwargs):return dict(task='chat',place_id='',category='',nearest=False,question='',reply='헤헤, 천천히 골라주세요!')
        m.ai.interpret=casual
        await c.submit('오 좀 빠르네','pending-social','thread');await c.task
        assert c.clarification('thread')['id']==pending['id']
        assert not m.bridge.calls
        await c.close();await m.close()
    asyncio.run(run())


def test_number_correction_selects_only_latest_choice(config):
    async def run():
        m=manager(config);p=build_choices(m,'주차장에 자리 있어?',[])
        assert selection(p,'1번 말고 2번이야')==p['options'][1]['id']
        await m.close()
    asyncio.run(run())


def test_cancel_during_clarification_does_not_prompt_for_another_destination(config):
    async def run():
        m=manager(config);c=Conversation(m,None,m.ai)
        await c.submit('주차장에 자리 있어?','cancel-pending-start','thread');await c.task
        await c.submit('취소','cancel-pending-end','thread');await c.task
        assert c.clarification('thread') is None and c.preview('thread') is None
        assert '멈출게요' in c.history('thread')[-1]['text'] and not m.bridge.calls
        await c.close();await m.close()
    asyncio.run(run())


@pytest.mark.parametrize('text',['여기는 아니야','거긴 아닌데','ㄴㄴ','이쪽은 아니에요'])
def test_natural_rejection_preserves_navigation_map_intent(config,text):
    async def run():
        m=manager(config);c=Conversation(m,None,m.ai)
        await c.submit('주차장으로 가줘','natural-start','thread');await c.task
        await c.submit(text,'natural-reject','thread');await c.task
        assert c.clarification('thread') is None
        assert c.map_context('thread')['task']=='navigate'
        assert c.map_context('thread')['question']=='주차장으로 가줘'
        assert '이동 요청은 유지' in c.history('thread')[-1]['text']
        assert m.ai.calls==1 and not m.bridge.calls
        await c.close();await m.close()
    asyncio.run(run())


def test_main_entrance_choices_use_note_not_unrelated_semantic_door(config):
    async def run():
        m=manager(config)
        m.catalog.semantic.save(Feature(id='sem_nuri',name='누리관',kind='building'))
        m.catalog.semantic.save(Feature(id='sem_plaza',name='누리관 광장 연결 출입구',kind='entrance',parent_id='sem_nuri'))
        assert build_choices(m,'누리관 정문으로 가줘',[]) is None
        m.catalog.places['nuri'].note='정문'
        p=build_choices(m,'누리관 정문으로 가줘',[])
        assert [o['id'] for o in p['options']]==['nuri']
        assert selection(p,'ㅇㅇ')=='nuri'
        await m.close()
    asyncio.run(run())
