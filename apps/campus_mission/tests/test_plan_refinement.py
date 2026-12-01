import asyncio
import json
import pytest
from campus_mission.conversation import Conversation
from campus_mission.manager import Manager
from campus_mission.ai import AI
from campus_mission.dialogue_grounding import plan_refinement
from campus_mission.semantic import Feature, ObservationPlanner
from campus_mission.observation_task import compile_task
from test_mission import config,catalog,FakeAI,FakeBridge
from test_semantic import calibrated,feature


def model_intent(task, question='', target='sem_cafe_door', reply='같은 입구를 살펴볼게요. 표시한 위치가 맞나요?'):
    return dict(task=task,place_id=target if task=='inspect' else '',question=question,
                nearest=False,category='',reply=reply)


class ScriptedModelAI(FakeAI):
    model_dialogue=True
    def __init__(self,*answers):
        self.answers=iter(answers);self.turns=[]
    async def interpret(self,text,places,history=None):
        self.turns.append((text,history))
        return next(self.answers)


def test_revision_keeps_model_resolved_goal_and_reaches_model_again(config):
    async def run():
        original='누리관 입구 통행 확인해줘'
        resolved='누리관 입구 통행 상태를 중앙 정면에서 확인하기'
        ai=ScriptedModelAI(model_intent('inspect',original,'nuri'),model_intent('inspect',resolved,'nuri'))
        m=Manager(catalog(config),FakeBridge(),ai,config['data_dir']);c=Conversation(m,None,m.ai)
        await c.submit('누리관 입구 통행 확인해줘','original-review','thread');await c.task
        await c.revise_plan('thread','original-review')
        count=len(c.history('thread'));await c.revise_plan('thread','original-review');assert len(c.history('thread'))==count
        await c.submit('조금 더 입구 중앙쪽을 바라보고 확인해줘','refine-review','thread');await c.task
        p=c.preview('thread');assert p['request_key']=='refine-review' and p['approval']=='destination_pending'
        assert p['decision']['place_id']=='nuri' and p['decision']['question']==resolved
        assert len(ai.turns)==2 and original in str(ai.turns[1][1])
        assert not m.bridge.calls and not m.history()
        await c.close();await m.close()
    asyncio.run(run())


@pytest.mark.parametrize('text',['가운데가 무슨 뜻이야?','주차장으로 가줘','가지 마','카페에서 멀리 날아서 가줘','가운데에서 볼 수 있어?'])
def test_refinement_does_not_turn_other_intents_into_movement(config,text):
    c=catalog(config)
    p=dict(approval='revision_requested',request='누리관 통행 확인해줘',decision=dict(task='inspect',place_id='nuri'))
    assert plan_refinement(p,text,list(c.places.values())) is None


def test_model_resolves_view_refinement_before_any_search_dispatch(config, monkeypatch):
    async def run():
        from campus_mission import web_search
        ai=AI(); requests=[]
        objective='파라다이스카페 입구의 통행 상태를 중앙 정면에서 확인하기'
        reply='같은 카페 입구를 정면에서 살펴볼게요. 표시된 위치가 맞나요?'
        async def request(payload):
            requests.append(payload)
            return {'output':[{'type':'function_call','name':'propose_mission','arguments':json.dumps(
                dict(task='inspect',place_id='sem_cafe_door',nearest=False,category='',
                     question=objective,reply=reply))}]}
        async def no_search(*args):pytest.fail('The model selected inspection, not web search')
        ai.request=request
        monkeypatch.setattr(web_search,'answer_question',no_search)
        history=[{'role':'user','content':'파라다이스카페 입구 통행 상태를 확인해줘'},
                 {'role':'assistant','content':'카페 입구를 살펴볼 계획이에요. 지도 위치를 확인해 주세요.'}]
        result=await ai.interpret('카페 입구를 좀 더 정확하게 가운데에서 확인하라고',
                                  cafe_catalog(config).semantic.targets(),history)
        assert len(requests)==1 and history[0] in requests[0]['input']
        assert result['task']=='inspect' and result['place_id']=='sem_cafe_door'
        assert result['question']==objective and result['reply']==reply
    asyncio.run(run())


def test_parking_parent_uses_only_measured_sections_and_not_entry(config):
    c=calibrated(catalog(config));parent=c.semantic.save(Feature(id='sem_lot',name='주차장',kind='parking'))
    for i,x in enumerate((-2.,2.)):
        c.semantic.save(feature(fid=f'sem_section_{i}',name=f'관측 구간 {i}',kind='parking_section',parent_id=parent.id,points=[(x,0)]))
    c.semantic.save(Feature(id='sem_lot_entry',name='주차장 입구',kind='entrance',parent_id=parent.id))
    p=ObservationPlanner(c);task=compile_task(p,parent,'주차장에 빈자리 있는지 확인해줘')
    assert task.coverage_scope=='verified_sections_only' and task.min_views==2
    assert {f.id for f in task.features}=={'sem_section_0','sem_section_1'}
    with pytest.raises(ValueError,match='검증'):compile_task(p,parent,'주차장 입구 막혔는지 확인해줘')
    with pytest.raises(ValueError,match='전체'):compile_task(p,parent,'주차장 전체 빈자리 확인해줘')
    result=p.plan(parent.id,question='주차장에 빈자리 있는지 확인해줘')
    assert len(result['stops'])>=2 and result['observation_task']['coverage_scope']=='verified_sections_only'


def test_centered_request_enforces_frontal_camera(config):
    c=calibrated(catalog(config));f=c.semantic.save(feature(fid='sem_door',name='카페 입구',kind='entrance',geometry_type='LineString',points=[(-1,0),(1,0)]))
    result=ObservationPlanner(c).plan(f.id,question='카페 입구 중앙을 정면에서 바라보고 확인해줘')
    assert result['observation_task']['frontal_view']
    assert all(s['view_quality']['image_center_error_deg']<=5 and s['view_quality']['surface_view_angle_deg']<=10 for s in result['stops'])


REFINEMENTS=[
 ('아니 위치가 맞기는 한데 바라보는 방향이 살짝 기울어져있는것같아서 확실히 카페 정면을 바라볼수있게 해서확인해줘',
  '파라다이스카페 입구의 상황을 중앙 정면에서 바라보고 확인하기'),
 ('카페 정면을 바라봐줘', '파라다이스카페 입구의 상황을 정면에서 바라보고 확인하기'),
 ('같은 입구를 화면 가운데에 보이게 확인해줘',
  '파라다이스카페 입구의 상황을 화면 가운데에 보이게 확인하기'),
 ('조금 더 가까이에서 확인해줘', '파라다이스카페 입구의 상황을 조금 더 가까이에서 확인하기'),
 ('조금 멀리서 바라봐줘', '파라다이스카페 입구의 상황을 조금 멀리서 바라보고 확인하기'),
 ('입구를 똑바로 바라봐줘', '파라다이스카페 입구의 상황을 똑바로 바라보고 확인하기'),
]


def cafe_catalog(config):
    import yaml
    from pathlib import Path
    path=Path(config['map_yaml']);meta=yaml.safe_load(path.read_text())
    meta.update(resolution=.2,origin=[-10.,-10.,0.]);path.write_text(yaml.safe_dump(meta))
    c=calibrated(catalog(config))
    c.semantic.save(Feature(id='sem_cafe',name='파라다이스카페',kind='cafe'))
    c.semantic.save(feature(fid='sem_cafe_door',name='파라다이스카페 중앙 유리 출입부',
        aliases=['파라다이스카페 입구'],kind='entrance',parent_id='sem_cafe',
        geometry_type='LineString',points=[(-1,0),(1,0)]))
    c.semantic.save(feature(fid='sem_bench',name='파라다이스카페 앞 벤치',kind='bench',parent_id='sem_cafe',points=[(2,1)]))
    return c


@pytest.mark.parametrize('correction,resolved',REFINEMENTS)
def test_full_conversation_revision_keeps_object_and_generates_real_poses(config,correction,resolved):
    async def run():
        original='파라다이스카페 입구로 가서 지금 상황이 어떤지 좀 확인해봐줘'
        # The model resolves the referenced object and objective before planning;
        # raw correction text is history, not a second facility-selection input.
        objectives=[resolved,resolved+'; 입구 정면을 바라보고 확인']
        ai=ScriptedModelAI(*(model_intent('inspect',scope) for scope in [original,*objectives]))
        m=Manager(cafe_catalog(config),FakeBridge(),ai,config['data_dir']);c=Conversation(m,None,m.ai)
        await c.submit(original,'first','thread');await c.task
        assert c.preview('thread')['route']['status']=='awaiting_destination'
        await c.revise_plan('thread','first')
        for i,text in enumerate([correction,'다시 입구 정면을 바라봐줘']):
            await c.submit(text,'update-'+str(i),'thread');await c.task
            plan=c.preview('thread')
            assert plan['request_key']=='update-'+str(i) and plan['approval']=='destination_pending'
            assert plan['decision']['question']==objectives[i]
            assert plan['plan']['observation_task']['references'][0]['id']=='sem_cafe_door'
            assert plan['route']['status']=='awaiting_destination' and c.state['phase']=='completed'
            if i or any(w in text for w in ('정면','가운데','똑바로')):
                assert plan['plan']['observation_task']['frontal_view']
                assert all(p['view_quality']['surface_view_angle_deg']<=10 for p in plan['plan']['stops'])
        assert len(ai.turns)==3 and all(original in str(turn[1]) for turn in ai.turns[1:])
        assert not m.bridge.calls and not m.history()
        await c.close();await m.close()
    asyncio.run(run())


@pytest.mark.parametrize('next_text',['벤치 중앙을 확인해줘','카페 정면 말고 벤치 가운데를 확인해줘','누리관 정면을 확인해줘','카페는 언제 생겼어?','커피 사다줘'])
def test_revision_does_not_swallow_new_target_or_topic(config,next_text):
    c=cafe_catalog(config)
    p=dict(approval='pending',request='파라다이스카페 입구 확인해줘',decision=dict(task='inspect',place_id='sem_cafe_door'))
    assert plan_refinement(p,next_text,list(c.places.values())+c.semantic.targets()) is None


def test_failed_refinement_survives_chat_and_can_be_corrected(config):
    async def run():
        original='파라다이스카페 입구 확인해줘'
        focused='어느 쪽으로 바꿔볼까요? 이 계획으로는 아직 출발하지 않을게요.'
        ai=ScriptedModelAI(model_intent('inspect',original),
            model_intent('revise_plan',reply=focused),
            model_intent('chat',reply='천천히 같이 확인해 봐요!'),
            model_intent('inspect',original+'; 입구 정면을 바라보고 확인'))
        m=Manager(cafe_catalog(config),FakeBridge(),ai,config['data_dir']);c=Conversation(m,None,m.ai)
        await c.submit(original,'first','thread');await c.task
        old=c.preview('thread')['plan']['stops']
        await c.submit('방향을 조금 바꿔서 확인해줘','unclear','thread');await c.task
        assert c.preview('thread')['plan']['stops']==old
        assert c.preview('thread')['approval']=='revision_requested'
        assert c.history('thread')[-1]['text']==focused and c.history('thread')[-1]['role']=='assistant'
        with pytest.raises(ValueError):await c.execute_plan('thread','first')
        await c.submit('고마워','chat','thread');await c.task
        await c.submit('그 입구 정면을 바라봐줘','fixed','thread');await c.task
        assert c.preview('thread')['request_key']=='fixed' and c.preview('thread')['approval']=='destination_pending'
        assert c.preview('thread')['plan']['observation_task']['frontal_view']
        assert len(ai.turns)==4
        assert all(op=='plan' for op,_ in m.bridge.calls)
        await c.close();await m.close()
    asyncio.run(run())



def test_accepted_view_constraints_survive_followup_without_growing_history(config):
    c=cafe_catalog(config);places=c.semantic.targets()
    p=dict(approval='pending',request='파라다이스카페 입구 확인해줘',decision=dict(task='inspect',place_id='sem_cafe_door'))
    for text in ('입구 정면을 바라봐줘','조금 더 가까이에서 확인해줘','화면 가운데에 보이게 확인해줘'):
        decision=plan_refinement(p,text,places);assert decision
        p['decision']=decision
    door=next(f for f in c.semantic.features() if f.id=='sem_cafe_door')
    task=compile_task(ObservationPlanner(c),door,decision['question'],decision['view_adjustment'])
    assert task.frontal and task.max_distance==4
    assert len(decision['view_adjustment'])<100


@pytest.mark.parametrize('text',['주차장 전체가 다 비어있다는 거야?','그래서 자리가 있다는 거야?','그럼 영업중이라는 뜻이야?'])
def test_result_question_uses_execution_state_not_search(text):
    from campus_mission.dialogue_grounding import asks_observation_result
    assert asks_observation_result(text)
    assert not asks_observation_result('주차장 전체 빈자리 확인해줘')
