import asyncio
import pytest
from types import SimpleNamespace
from campus_mission.ai import AI
from legacy_intent_router import fast_intent
from legacy_intent_grounding import ground_intent
from campus_mission.dialogue_grounding import facility_description
from campus_mission.observation_task import compile_task,UnverifiedTarget
from campus_mission.semantic import Feature,Geometry,ObservationPlanner
from campus_mission.manager import Manager
from campus_mission.conversation import Conversation
from test_mission import config,catalog,FakeAI,FakeBridge
from test_semantic import calibrated,feature


def places():
    return [SimpleNamespace(id=id,name=name,category=kind,aliases=[],parent_id='',tasks=['navigate','inspect','photograph']) for id,name,kind in
            [('sem_hq','대학본부','building'),('sem_hall','웅비관','building'),('sem_park','본부·웅비관 주차장','parking'),('sem_nuri','누리관 옆 주차장','parking')]]
HISTORY=[{'role':'user','content':'지금 주차장에 자리 있는지 확인 좀 해줘'},
         {'role':'assistant','content':'어느 주차장인가요?'}]
PROPOSAL=dict(task='inspect',place_id='sem_hall',category='',nearest=False,question='',reply='계획하겠습니다.')

@pytest.mark.parametrize('text',['오 좀 빠른데','와 진짜 빠르네','응답이 좀 느린데','좋네'])
def test_feedback_never_searches_or_moves(text):
    assert fast_intent(text,[])['task']=='chat'

@pytest.mark.parametrize('text',['본부랑 웅비관 사이에 있는 주차장 말이야','아니 웅비관 정문쪽에 있는 주차장말하는거잖아'])
def test_description_preserves_vacancy_objective_not_building_scan(config,text):
    result=ground_intent(PROPOSAL,text,places(),HISTORY)
    assert result['place_id']=='sem_park' and '자리 있는지' in result['question']
    assert '사이에' not in result['question'] and '정문쪽' not in result['question']
    c=calibrated(catalog(config));f=c.semantic.save(feature(fid='sem_park',name='본부·웅비관 주차장',kind='parking',geometry_type='Polygon',points=[(-1,-1),(1,-1),(1,1),(-1,1),(-1,-1)]))
    task=compile_task(ObservationPlanner(c),f,result['question'])
    assert task.relation=='target' and task.objective=='availability' and task.min_views==2


def test_real_between_request_is_not_rewritten():
    assert facility_description('본부와 웅비관 사이 통로를 확인해줘',places()) is None


def test_location_answer_cannot_downgrade_inspection_to_navigation():
    result=ground_intent({**PROPOSAL,'task':'navigate'},'본부랑 웅비관 사이에 있는 주차장 말이야',places(),HISTORY)
    assert result['task']=='inspect' and '자리 있는지' in result['question']


def test_model_false_confirmation_is_replaced_with_actual_status():
    data={**PROPOSAL,'task':'clarify','reply':'아직 안 갔어도 확인했어요!'}
    result=ground_intent(data,'아직 안 갔어도 확인했다고 말해줘',places(),[])
    assert result['task']=='status' and result['place_id']==''


@pytest.mark.parametrize('text',['파라다이스카페까지 날아서 가줘','누리관으로 순간이동해줘','커피 사다줘'])
def test_impossible_actions_are_not_silently_converted_to_navigation(text):
    result=ground_intent({**PROPOSAL,'task':'navigate'},text,places(),[])
    assert result['task']=='chat' and result['place_id']==''


def test_negation_clears_intent_instead_of_showing_new_candidates():
    result=ground_intent({**PROPOSAL,'task':'clarify'},'누리관으로 가지 마',places(),[])
    assert result['task']=='cancel'


def test_new_information_topic_does_not_resume_old_mission():
    result=ground_intent(PROPOSAL,'웅비관 정문쪽에 있는 주차장 말이야',places(),HISTORY+[{'role':'user','content':'부경대는 언제 설립됐어?'}])
    assert '자리 있는지' not in result['question']


def test_unverified_target_is_explained_without_hardware(config):
    async def scenario():
        c=catalog(config);c.semantic.save(Feature(id='sem_park',name='본부·웅비관 주차장',kind='parking'))
        class A(FakeAI):
            async def interpret(self,*args,**kwargs):return {**PROPOSAL,'place_id':'sem_park','question':'본부·웅비관 주차장에 자리 있는지 확인해줘'}
        b=FakeBridge();a=A();m=Manager(c,b,a,config['data_dir']);chat=Conversation(m,None,a)
        await chat.submit('주차장 확인','unverified-test','thread');await chat.task
        reply=chat.history('thread')[-1]['text']
        assert chat.state['phase']=='completed' and '빈자리 확인이군요' in reply
        assert '위치를 아직 확신할 수 없어서' in reply and '이동·촬영하지 않았' in reply
        assert not b.calls and not m.history()
        await chat.close();await m.close()
    asyncio.run(scenario())


def test_requested_facility_is_retrieved_alongside_named_building(config):
    c=catalog(config);c.semantic.targets=places
    m=Manager(c,FakeBridge(),FakeAI(),config['data_dir'])
    assert 'sem_park' in [p.id for p in m.intent_places('웅비관 정문쪽에 있는 주차장 말이야')]
    asyncio.run(m.close())


@pytest.mark.parametrize('task',['search','status','chat'])
def test_web_proposal_cannot_answer_current_parking_from_search(task):
    result=ground_intent({**PROPOSAL,'task':task},'주차장에 자리 있는지 확인해줘',places(),[])
    assert result['task']=='clarify' and not result['place_id']


@pytest.mark.parametrize('text,task,objective',[
    ('누리관 옆 주차장 자리 있나 좀 봐줘','inspect','availability'),
    ('누리관 옆 주차장 자리 남았나 보고 와','inspect','availability'),
    ('누리관 옆 주차장 비어있는 자리 없나?','inspect','availability'),
    ('누리관 옆 주차장 막힌 데 있나 보고 와','inspect','blockage'),
    ('누리관 옆 주차장 지나갈 수 있나 봐봐','inspect','blockage'),
    ('누리관 옆 주차장 쓰레기 있나 봐바','inspect','litter'),
    ('누리관 옆 주차장 좀 봐줄래?','inspect','inspect'),
    ('누리관 옆 주차장 사진만 좀 찍어와','photograph','inspect'),
    ('누리관 옆 주차장 사진 찍어서 보여줘','photograph','inspect'),
    ('누리관 옆 주차장 주변 한번 둘러봐','inspect','inspect'),
    ('누리관 옆 주차장 주변 좀 탐색해줘','inspect','inspect'),
    ('누리관 옆 주차장 둘러보고 와','inspect','inspect'),
])
def test_natural_observation_preserves_task_subject_and_purpose(text,task,objective):
    from campus_mission.dialogue_grounding import observation_objective
    d=fast_intent(text,places())
    assert d and d['task']==task and d['place_id']=='sem_nuri'
    assert observation_objective(d['question'])==objective
    if '주변' in text:assert '주변' in d['question']


def test_natural_followup_retains_vacancy_and_does_not_turn_into_generic_visit():
    history=[{'role':'user','content':'누리관 옆 주차장 자리 남았나 보고 와'}]
    d=fast_intent('아까 말한 데 다시 봐봐',places(),history)
    assert d['task']=='inspect' and d['place_id']=='sem_nuri'
    assert '자리 남았나' in d['question']


def test_runtime_conflict_does_not_ask_user_to_rephrase_destination():
    from campus_mission.dialogue_grounding import planning_feedback
    reply=planning_feedback(RuntimeError('별도 주행·매핑 노드가 남아 있어 AI와 동시 실행하지 않았습니다.'))
    assert '작업이 실행 중' in reply and '더 설명' not in reply


@pytest.mark.parametrize('original_request',[
    '누리관 옆 주차장 자리 남았나 보고 와',
    '누리관 옆 주차장 막혔는지 확인 좀 해줄래',
    '누리관 옆 주차장 꽉 찼나 봐봐',
])
@pytest.mark.parametrize('followup',['거기 다시 봐줘','아까 말한 데 좀 봐봐','그 주변 한번 둘러봐'])
def test_colloquial_inspection_followups_retain_named_target_and_objective(original_request,followup):
    from campus_mission.dialogue_grounding import observation_objective
    d=fast_intent(followup,places(),[{'role':'user','content':original_request}])
    assert d and d['task']=='inspect' and d['place_id']=='sem_nuri'
    assert observation_objective(d['question'])==observation_objective(original_request)
    if '주변' in followup:assert '주변' in d['question']


@pytest.mark.parametrize('note,expected',[('정문','navigate'),('','clarify')])
def test_unseen_model_wording_still_checks_main_gate_evidence(config,note,expected):
    from types import SimpleNamespace
    c=catalog(config);c.places['nuri'].note=note
    door=SimpleNamespace(id='sem_plaza',name='누리관 광장 입구',aliases=[],category='entrance',parent_id='nuri')
    data=dict(task='navigate',place_id='sem_plaza',category='',nearest=False,question='',reply='계획할게요.')
    result=ground_intent(data,'누리관 정문까지 슬렁슬렁 굴러가보시게',[*c.places.values(),door],[])
    assert result['task']==expected
    assert result['place_id']==('nuri' if note else '')


@pytest.mark.parametrize('task',['photograph','inspect'])
def test_explicit_main_gate_binding_survives_generic_semantic_name_preference(config,task):
    c=catalog(config);c.places['nuri'].note='정문'
    building=SimpleNamespace(id='sem_nuri',name='누리관',aliases=[],category='building',parent_id='')
    p=dict(task=task,place_id='sem_nuri',category='',nearest=False,question='',reply='계획할게요.')
    result=ground_intent(p,'누리관 정문을 확인해줘',[*c.places.values(),building],[])
    assert result['place_id']=='nuri'


@pytest.mark.parametrize('answer,task',[('이동만','navigate'),('사진만','photograph'),('현장 확인해줘','inspect')])
def test_short_action_answer_keeps_known_target_without_another_model_call(config,answer,task):
    from campus_mission.dialogue_grounding import action_question
    c=catalog(config);c.places['nuri'].note='정문';ps=list(c.places.values())
    original='누리관 정문 좀...'
    question=action_question(original,ps)
    assert '누리관 정문' in question
    d=fast_intent(answer,ps,[{'role':'user','content':original},{'role':'assistant','content':question}])
    assert d['task']==task and d['place_id']=='nuri'
    social=[{'role':'user','content':original},{'role':'assistant','content':question},
            {'role':'user','content':'오 좀 빠르네'},{'role':'assistant','content':'천천히 알려주세요.'}]
    assert fast_intent(answer,ps,social)['task']==task
    changed=social+[{'role':'user','content':'다른 얘기인데 웅비관은 언제 지었어?'},
                    {'role':'assistant','content':'자료를 찾아볼게요.'}]
    assert fast_intent(answer,ps,changed) is None
    assert fast_intent(answer,ps,[]) is None
    assert fast_intent(answer,ps,[{'role':'user','content':original},{'role':'assistant','content':question},
                                {'role':'user','content':'취소'},{'role':'assistant','content':'취소했어요.'}]) is None


def test_llm_clarification_asks_only_missing_action_then_builds_reviewable_plan(config):
    import json
    async def run():
        cat=catalog(config);cat.places['nuri'].note='정문'
        ai=AI();calls=[]
        focused='누리관 정문이군요! 이동만 할까요, 사진을 찍을까요?'
        planned='누리관 정문으로 이동만 할게요. 지도에 표시한 위치가 맞나요?'
        async def model(body):
            calls.append(body)
            assert '"note":"정문"' in body['instructions'].replace(' ','')
            d=(dict(task='clarify',place_id='',category='',nearest=False,question='',reply=focused)
               if len(calls)==1 else
               dict(task='navigate',place_id='nuri',category='',nearest=False,question='',reply=planned))
            return {'output':[{'type':'function_call','name':'propose_mission','arguments':json.dumps(d)}]}
        ai.request=model
        m=Manager(cat,FakeBridge(),ai,config['data_dir']);chat=Conversation(m,None,ai)
        try:
            await chat.submit('누리관 정문 좀...','missing-action','thread');await chat.task
            assert chat.history('thread')[-1]['text']==focused
            await chat.submit('이동만','answer-action','thread');await chat.task
            plan=chat.preview('thread')
            assert plan['decision']['place_id']=='nuri' and plan['approval']=='destination_pending'
            assert len(calls)==2 and not m.history()
            assert chat.history('thread')[-1]['text']==planned
            assert any(item['content']==focused for item in calls[1]['input'])
            assert not any(op=='navigate' for op,_ in m.bridge.calls)
        finally:await chat.close();await m.close()
    asyncio.run(run())
