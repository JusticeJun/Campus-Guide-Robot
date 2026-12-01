import asyncio
import copy
import json
import math
import time
from pathlib import Path
import pytest
import yaml
from test_mission import config,catalog,FakeAI,FakeBridge
from test_semantic import calibrated,feature
from campus_mission.manager import Manager
from campus_mission.conversation import Conversation
from campus_mission.parking_policy import add_departure,validate_departure,confirm_departure,outside
from campus_mission.dialogue_grounding import parking_refinement


def parking_catalog(config):
    path=Path(config['map_yaml']);meta=yaml.safe_load(path.read_text());meta.update(resolution=.3,origin=[-15.,-15.,0.]);path.write_text(yaml.safe_dump(meta))
    c=calibrated(catalog(config))
    parent=c.semantic.save(feature(fid='sem_lot',name='누리관 옆 주차장',kind='parking',geometry_type='Polygon',points=[(-3,-4),(3,-4),(3,4),(-3,4),(-3,-4)]))
    c.semantic.save(feature(fid='sem_section',name='누리관 주차열',kind='parking_section',parent_id=parent.id,points=[(2,0)]))
    return c


def base_plan(c):
    return dict(target_id='sem_lot',target_name='누리관 옆 주차장',map_fingerprint=c.fingerprint,
        stops=[dict(pose=dict(x=-1.,y=0.,yaw=0.),sample_ids=[0])],samples=[(2,0)],
        observation_task={'references':[{'id':'sem_section','revision':1}],'coverage_scope':'verified_sections_only'})


def test_exit_is_outside_exclusion_and_never_capture_target(config):
    c=parking_catalog(config);p=add_departure(c,base_plan(c))
    assert p['capture_mode']=='on_route' and p['stops'][-1]['role']=='exit' and p['stops'][-1]['capture'] is False
    assert outside(p['departure']['zones'],p['stops'][-1]['pose'])
    validate_departure(c,p)
    with pytest.raises(ValueError):validate_departure(c,base_plan(c))
    with pytest.raises(RuntimeError):confirm_departure(c,p,{'map_match':True,'pose':{'x':0,'y':0,'yaw':0}})
    confirm_departure(c,p,{'map_match':True,'pose':p['stops'][-1]['pose']})


def test_parking_named_as_landmark_does_not_convert_an_outside_facility_to_parking_survey(config):
    from campus_mission.parking_policy import needs_departure
    c=parking_catalog(config);c.semantic.save(feature(fid='sem_booth',name='주차장 끝 흡연부스',kind='smoking_area',points=[(9,9)]))
    p={'target_id':'sem_booth','stops':[{'pose':{'x':9,'y':9,'yaw':0}}]}
    assert not needs_departure(c,p,'주차장 끝 흡연부스 확인')
    p['stops'][0]['pose'].update(x=0,y=0)
    assert needs_departure(c,p,'흡연부스 확인')


@pytest.mark.parametrize('text',[
 '그냥 주차장은 일직선으로 달리면서 확인하면 될거같은데? 그리고 주차장을 나와서 vlm 추론을 시작해줘',
 '통로를 따라 쭉 가며 사진 찍어줘', '분석은 주차장 밖에서 해줘', '사진은 주행 후가 아니라 주행 중 찍고 나와서 분석해줘',
])
def test_route_correction_keeps_selected_parking_and_original_objective(config,text):
    c=parking_catalog(config);p={'approval':'pending','decision':dict(task='inspect',place_id='sem_lot',question='빈자리 있나 확인해줘')}
    d=parking_refinement(p,text,c.semantic.targets())
    assert d['place_id']=='sem_lot' and d['question']==p['decision']['question']
    assert d['execution_adjustment']=={'prefer_straight':True,'analysis_after_exit':True}


def test_other_parking_or_cancel_does_not_reuse_old_target(config):
    c=parking_catalog(config);c.semantic.save(feature(fid='sem_other_lot',name='본부 주차장',kind='parking',points=[(6,0)]))
    p={'approval':'pending','decision':dict(task='inspect',place_id='sem_lot',question='빈자리 확인')}
    for text in ('취소하고 쭉 가줘','본부 주차장을 일직선으로 살펴봐','주차장은 언제 생겼어?'):
        assert parking_refinement(p,text,c.semantic.targets()) is None


@pytest.mark.parametrize('failure',[None,'exit','missed','stale_photo','wrong_heading'])
def test_continuous_capture_exits_before_analysis_and_failures_never_analyze(config,failure):
    async def run():
        c=parking_catalog(config);p=add_departure(c,base_plan(c));events=[]
        class MovingBridge(FakeBridge):
            def __init__(self):super().__init__();self.tick=0;self.pose_list=[]
            async def call(self,op,**kw):
                if op=='navigate':
                    events.append('navigate');self.pose_list=kw['poses'];self.state.update(goal_id=kw['goal_id'],navigation='executing',pose=self.pose_list[0]);return {'accepted':True}
                if op=='status' and self.pose_list:
                    self.tick+=1
                    if self.tick>=3:
                        self.state.update(navigation='failed' if failure=='exit' else 'succeeded',pose=self.pose_list[-1]);events.append('exit')
                    elif failure=='missed':self.state['pose']={'x':8,'y':8,'yaw':0}
                    return copy.deepcopy(self.state)
                if op=='capture_moving':
                    events.append('capture');photo=await super().call('capture',**kw);photo['moving_capture']=True
                    if failure=='stale_photo':photo['received_at']=kw['after']-1
                    if failure=='wrong_heading':photo['pose']={**photo['pose'],'yaw':math.pi}
                    return photo
                return await super().call(op,**kw)
        class AI(FakeAI):
            async def analyze(self,*args):
                assert outside(p['departure']['zones'],b.state['pose']);events.append('analyze');return await super().analyze(*args)
        b=MovingBridge();m=Manager(c,b,AI(),config['data_dir'])
        await m.start(dict(task='inspect',place_id='sem_lot',question='빈자리 확인',request_key='moving-test'),approved_plan=p)
        await m.runner
        mission=m.history()[0]
        assert events.count('navigate')==1
        if failure:assert mission['state']=='failed' and 'analyze' not in events
        else:
            assert mission['state']=='succeeded' and events.index('capture')<events.index('exit')<events.index('analyze')
            assert len(mission['photos'])==1 and mission['photos'][0]['moving_capture']
        await m.close()
    asyncio.run(run())


def test_multiturn_parking_refinement_does_not_call_model_again(config):
    async def run():
        c=parking_catalog(config)
        class AI(FakeAI):
            calls=0
            async def interpret(self,*args,**kwargs):
                self.calls+=1
                if self.calls>1:pytest.fail('Bound parking correction went back to model/clarification')
                return dict(task='inspect',place_id='sem_lot',question='누리관 주차장 빈자리 확인',reply='')
        b=FakeBridge();m=Manager(c,b,AI(),config['data_dir']);chat=Conversation(m,None,m.ai)
        await chat.submit('누리관 주차장 자리 있나 확인','lot','thread');await chat.task
        initial=chat.preview('thread')
        assert initial['plan']['departure'] and initial['approval']=='destination_pending'
        previous='lot'
        for i,text in enumerate(('일직선으로 달리면서 확인해줘','분석은 주차장 밖에서 해줘')):
            await chat.confirm_destination('thread',previous);await chat.task
            assert chat.preview('thread')['approval']=='pending'
            await chat.submit(text,'correction'+str(i),'thread');await chat.task
            plan=chat.preview('thread');assert plan['request_key']=='correction'+str(i) and plan['decision']['place_id']=='sem_lot'
            assert plan['approval']=='destination_pending' and plan['route']['status']=='awaiting_destination'
            assert plan['decision']['question']==initial['decision']['question']
            assert plan['plan']['capture_mode']=='on_route' and plan['plan']['departure']['analysis_after_exit']
            assert plan['plan']['observation_task']['objective']=='availability'
            with pytest.raises(ValueError):await chat.execute_plan('thread',previous)
            with pytest.raises(ValueError):await chat.execute_plan('thread',plan['request_key'])
            previous=plan['request_key']
            assert chat.clarification('thread') is None
        assert not any(op in ('navigate','capture','capture_moving') for op,_ in b.calls)
        await chat.close();await m.close()
    asyncio.run(run())


def test_choice_with_number_and_name_then_parking_correction(config):
    async def run():
        c=parking_catalog(config)
        c.semantic.save(feature(fid='sem_other_lot',name='본부·웅비관 주차장',kind='parking',points=[(9,9)]))
        class AI(FakeAI):
            calls=0
            async def interpret(self,*args,**kwargs):
                self.calls+=1
                if self.calls>1:pytest.fail('Confirmed choice/correction was reinterpreted')
                return dict(task='clarify',place_id='',category='',nearest=False,question='',reply='어느 주차장인가요?')
        b=FakeBridge();m=Manager(c,b,AI(),config['data_dir']);chat=Conversation(m,None,m.ai)
        await chat.submit('지금 주차장에 자리 있는지 확인 좀 해줘','parking-choice-start','thread');await chat.task
        options=chat.clarification('thread')['options']
        assert len(options)==2
        selected=next(p for p in options if p['id']=='sem_lot')
        await chat.submit(f"{selected['number']}번 누리관 옆 주차장을 말한 거야",'parking-choice-answer','thread');await chat.task
        first=chat.preview('thread')
        assert first and first['decision']['place_id']=='sem_lot' and first['plan']['departure']
        assert first['approval']=='destination_pending' and first['route']['status']=='awaiting_destination'
        await chat.confirm_destination('thread','parking-choice-answer');await chat.task
        assert chat.preview('thread')['approval']=='pending'
        await chat.submit('그냥 주차장은 일직선으로 달리면서 확인하면 될거같은데? 그리고 주차장을 나와서 vlm 추론을 시작해줘','parking-choice-refine','thread');await chat.task
        revised=chat.preview('thread')
        assert revised['request_key']=='parking-choice-refine' and revised['approval']=='destination_pending'
        assert revised['route']['status']=='awaiting_destination'
        assert revised['decision']['place_id']=='sem_lot'
        assert revised['decision']['question']==first['decision']['question']
        assert revised['plan']['capture_mode']=='on_route' and revised['plan']['departure']['analysis_after_exit']
        assert revised['plan']['stops'][-1]['role']=='exit'
        assert revised['plan']['observation_task']['objective']=='availability'
        with pytest.raises(ValueError):await chat.execute_plan('thread','parking-choice-answer')
        with pytest.raises(ValueError):await chat.execute_plan('thread','parking-choice-refine')
        assert chat.clarification('thread') is None and m.ai.calls==1
        assert not any(op in ('navigate','capture','capture_moving') for op,_ in b.calls)
        await chat.close();await m.close()
    asyncio.run(run())
