import asyncio
import copy
import time
import pytest
from fastapi.testclient import TestClient
from campus_mission.app import create_app
from campus_mission.conversation import Conversation
from campus_mission.manager import Manager
from campus_mission.plan_preview import planning_signature
from test_mission import config,catalog,FakeAI,FakeBridge


class ActionAI(FakeAI):
    async def interpret(self,text,places,history=None):
        return dict(task='inspect',place_id='nuri',nearest=False,category='',question=text,reply='계획할게요.')


def test_destination_confirmation_precedes_any_route_and_cannot_authorize_motion(config):
    async def run():
        b=FakeBridge();m=Manager(catalog(config),b,ActionAI(),config['data_dir'])
        c=Conversation(m,None,m.ai)
        await c.submit('누리관 확인해줘','two-stages','thread');await c.task
        p=c.preview('thread')
        assert p['approval']=='destination_pending' and p['route']['legs']==[] and not b.calls
        with pytest.raises(ValueError):await c.execute_plan('thread','two-stages')
        await c.confirm_destination('thread','two-stages');await c.task
        assert c.preview('thread')['approval']=='pending'
        assert any(op=='plan' for op,_ in b.calls) and not m.history()
        assert not any(op in ('navigate','prepare_vehicle') for op,_ in b.calls)
        with pytest.raises(ValueError):await c.confirm_destination('thread','two-stages')
        await c.execute_plan('thread','two-stages');await c.task
        assert m.history()[0]['state']=='succeeded'
        await c.close();await m.close()
    asyncio.run(run())


def test_single_photo_survives_destination_route_approval_and_execution(config):
    class PhotoAI(FakeAI):
        async def interpret(self,text,places,history=None):
            return dict(task='photograph',place_id='nuri',nearest=False,category='',question=text,reply='계획할게요.')
    async def run():
        b=FakeBridge();m=Manager(catalog(config),b,PhotoAI(),config['data_dir'])
        c=Conversation(m,None,m.ai)
        await c.submit('누리관에 가서 사진 한장만 찍어줘','one-photo','thread');await c.task
        assert c.preview('thread')['plan']['photo_count']==1
        assert '한 장만' in c.history('thread')[-1]['text']
        await c.confirm_destination('thread','one-photo');await c.task
        await c.execute_plan('thread','one-photo');await c.task
        mission=m.history()[0]
        assert mission['state']=='succeeded' and len(mission['photos'])==1
        assert sum(op=='capture' for op,kw in b.calls)==1
        await c.close();await m.close()
    asyncio.run(run())


@pytest.mark.parametrize('cancel', [False, True])
def test_permission_joins_existing_preparation_and_cancel_cannot_start_later(config,cancel):
    async def run():
        b=FakeBridge();m=Manager(catalog(config),b,ActionAI(),config['data_dir'])
        complete=asyncio.Event()
        class Preparation:
            task=None;cancel_task=None;state={'phase':'localizing','message':'현재 위치 확인 중'}
            async def prepare(self):pytest.fail('must join existing preparation')
            async def cancel(self):
                self.task.cancel();self.state={'phase':'canceled'}
        r=Preparation();c=Conversation(m,r,m.ai)
        await c.submit('누리관 확인해줘','join','thread');await c.task
        await c.confirm_destination('thread','join');await c.task
        async def preparing():
            await complete.wait();b.state['ready']=True;r.state={'phase':'ready'}
        b.state['ready']=False;r.task=asyncio.create_task(preparing())
        await c.execute_plan('thread','join')
        for _ in range(20):
            if c.state.get('message','').startswith('주행 준비 중'):break
            await asyncio.sleep(.01)
        assert c.busy and not m.history() and c.state['phase']=='preparing'
        if cancel:await c.cancel()
        else:complete.set()
        await c.task
        if cancel:
            assert r.task.cancelled() and not m.history()
            complete.set();await asyncio.sleep(0)
            assert not any(op=='navigate' for op,_ in b.calls)
        else:assert m.history()[0]['state']=='succeeded'
        await c.close();await m.close()
    asyncio.run(run())


def test_unknown_location_is_prepared_without_arm_after_destination_confirmation(config):
    async def run():
        b=FakeBridge();b.state.update(ready=False,pose=None)
        m=Manager(catalog(config),b,ActionAI(),config['data_dir'])
        class Preparation:
            task=None;calls=[];state={'phase':'idle'}
            async def prepare(self,**kwargs):
                self.calls.append(kwargs)
                assert kwargs=={'arm':False}
                b.state.update(ready=True,pose={'x':0.,'y':0.,'yaw':0.})
                self.state={'phase':'localized'}
        r=Preparation();c=Conversation(m,r,m.ai)
        await c.submit('누리관 확인해줘','cold-plan','thread');await c.task
        assert not r.calls and not b.calls
        await c.confirm_destination('thread','cold-plan');await c.task
        assert r.calls==[{'arm':False}]
        assert c.preview('thread')['approval']=='pending' and not m.history()
        assert not any(op in ('navigate','prepare_vehicle','disarm_vehicle') for op,_ in b.calls)
        await c.close();await m.close()
    asyncio.run(run())


def test_destination_retry_recovers_carried_vehicle_then_plans_without_arm(config, monkeypatch):
    from campus_mission.runtime import Runtime
    async def no_wait(_): pass
    monkeypatch.setattr('campus_mission.runtime.asyncio.sleep', no_wait)
    async def run():
        b=FakeBridge();b.state['pose']={'x':1.,'y':1.,'yaw':1.}
        b.state.update(map_received=True,stationary=True,localization_session_id='old',
                       fcu={'connected':True,'armed':True,'mode':'HOLD'})
        original=b.call;new_samples=0
        async def call(op,**kwargs):
            nonlocal new_samples
            if op=='runtime':
                b.calls.append((op,kwargs));return {'nodes':['/bt_navigator']}
            if op=='disarm_vehicle':
                b.calls.append((op,kwargs));b.state['fcu'].update(armed=False);return b.state['fcu']
            if op=='status' and b.state['localization_session_id']=='new':
                new_samples+=1
                if new_samples>=4:b.state.update(ready=True,pose_valid=True,pose={'x':0.,'y':0.,'yaw':0.},reason='ready')
            return await original(op,**kwargs)
        b.call=call
        class Service:
            current='active';starts=0
            async def status(self):return self.current
            async def stop(self):
                assert not b.state['fcu']['armed'];self.current='inactive'
            async def start(self):
                self.starts+=1;self.current='active'
                b.state.update(localization_session_id='new',reason='waiting_registration',
                               external_navigation={'fresh':True,'ready':True})
        service=Service();m=Manager(catalog(config),b,ActionAI(),config['data_dir'])
        r=Runtime(b,m,service);c=Conversation(m,r,m.ai)
        await c.submit('누리관 확인해줘','carried','thread');await c.task
        stops=copy.deepcopy(c.preview('thread')['plan']['stops'])
        b.state.update(ready=False,pose=None,pose_valid=False,
                       reason='stop_latched: map correction jump; operator restart required')
        await c.confirm_destination('thread','carried');await c.task
        plan=c.preview('thread')
        assert r.state['phase']=='localized' and plan['approval']=='pending'
        assert plan['plan']['stops']==stops and plan['start']=={'x':0.,'y':0.,'yaw':0.}
        assert new_samples>=4 and service.starts==1
        assert not b.state['fcu']['armed'] and not m.history()
        assert not any(op in ('prepare_vehicle','navigate') for op,_ in b.calls)
        assert sum(op=='plan' for op,_ in b.calls)>0
        await c.close();await r.close();await m.close()
    asyncio.run(run())


@pytest.mark.parametrize('cancel_fails',[False,True])
def test_route_retry_finishes_previous_cancel_before_preparing_again(config,cancel_fails):
    from campus_mission.runtime import Runtime
    async def run():
        b=FakeBridge();m=Manager(catalog(config),b,ActionAI(),config['data_dir'])
        class PreparedNavigation:
            async def status(self): return 'active'
        r=Runtime(b,m,PreparedNavigation());c=Conversation(m,r,m.ai)
        await c.submit('누리관 확인해줘','cancel-retry','thread');await c.task
        b.state.update(ready=False,pose=None)
        r.request_id='old-preparation';r.state={'phase':'cancel_failed','message':'이전 준비 취소 미확인'}
        original=b.call
        async def call(op,**kwargs):
            if op=='runtime':
                return {'nodes':['/bt_navigator']}
            if op=='cancel_prepare_vehicle':
                b.calls.append((op,kwargs))
                if cancel_fails:raise RuntimeError('worker still unavailable')
                b.state.update(ready=True,pose={'x':0.,'y':0.,'yaw':0.})
                return {'armed':False}
            return await original(op,**kwargs)
        b.call=call
        await c.confirm_destination('thread','cancel-retry');await c.task
        plan=c.preview('thread')
        assert sum(op=='cancel_prepare_vehicle' for op,_ in b.calls)==1
        if cancel_fails:
            assert r.state['phase']=='cancel_failed' and plan['approval']=='destination_pending'
            assert not any(op=='plan' for op,_ in b.calls)
        else:
            assert r.state['phase']=='localized' and plan['approval']=='pending'
            assert any(op=='plan' for op,_ in b.calls)
        assert not any(op in ('prepare_vehicle','navigate') for op,_ in b.calls)
        assert not m.history()
        await c.close();await m.close()
    asyncio.run(run())


def test_interrupted_route_restores_destination_confirmation_without_starting(config):
    async def run():
        b=FakeBridge();m=Manager(catalog(config),b,ActionAI(),config['data_dir'])
        c=Conversation(m,None,m.ai)
        await c.submit('누리관 확인해줘','interrupted-route','thread');await c.task
        p=c.preview('thread');stops=copy.deepcopy(p['plan']['stops'])
        p['approval']='destination_confirmed';p['route']['status']='planning'
        c.save_plan('thread',p)
        restored=c.preview('thread')
        assert restored['approval']=='destination_pending' and restored['plan']['stops']==stops
        assert restored['route']['status']=='failed' and not b.calls
        await c.confirm_destination('thread','interrupted-route');await c.task
        assert c.preview('thread')['approval']=='pending' and not m.history()
        await c.close();await m.close()
    asyncio.run(run())


def test_even_ready_vehicle_waits_and_keeps_all_approved_poses(config,monkeypatch):
    async def run():
        m=Manager(catalog(config),FakeBridge(),ActionAI(),config['data_dir']);m.require_approval=True
        poses=[{'x':1.,'y':1.,'yaw':1.2},{'x':2.,'y':1.,'yaw':-.7}]
        async def plan(manager,decision,text,start=None,**kwargs):
            return {'request':text,'decision':decision,'start':m.bridge.state['pose'],'start_source':'live',
                    'signature':planning_signature(m.catalog),'approval':'destination_pending',
                    'plan':{'target_id':'nuri','target_name':'누리관 구간','map_fingerprint':m.catalog.fingerprint,
                            'stops':[{'pose':copy.deepcopy(p),'sample_ids':[i]} for i,p in enumerate(poses)]},
                    'route':{'status':'planned','legs':[]}}
        monkeypatch.setattr('campus_mission.plan_preview.preview_plan',plan)
        c=Conversation(m,None,m.ai)
        await c.submit('누리관 구간을 살펴봐줘','approval-many','thread');await c.task
        assert not m.history() and not m.bridge.calls
        with pytest.raises(ValueError,match='주행 허가'):await m.start({'request_key':'bypass','task':'inspect','place_id':'nuri'})
        def no_new_goals(*args):pytest.fail('Approved observation poses must not be silently regenerated')
        m.observation_plan=no_new_goals
        await c.confirm_destination('thread','approval-many');await c.task
        await c.execute_plan('thread','approval-many');await c.task
        assert [v['pose'] for op,v in m.bridge.calls if op=='navigate']==poses
        assert m.history()[0]['state']=='succeeded'
        with pytest.raises(ValueError):await c.execute_plan('thread','approval-many')
        await c.close();await m.close()
    asyncio.run(run())


def test_negative_answer_revokes_plan_and_new_request_needs_new_approval(config):
    async def run():
        m=Manager(catalog(config),FakeBridge(),ActionAI(),config['data_dir']);c=Conversation(m,None,m.ai)
        await c.submit('누리관 확인해줘','revise-old','thread');await c.task
        assert not m.history()
        await c.submit('아니야','revise-no','thread');await c.task
        assert c.preview('thread')['approval']=='revision_requested'
        with pytest.raises(ValueError):await c.execute_plan('thread','revise-old')
        await c.submit('누리관 입구를 확인해줘','revise-new','thread');await c.task
        assert c.preview('thread')['approval']=='destination_pending' and not m.history()
        with pytest.raises(ValueError):await c.execute_plan('thread','revise-old')
        await c.close();await m.close()
    asyncio.run(run())


def test_yes_only_approves_an_immediate_plan_offer(config):
    async def run():
        m=Manager(catalog(config),FakeBridge(),ActionAI(),config['data_dir']);c=Conversation(m,None,m.ai)
        await c.submit('누리관 확인해줘','yes-plan','thread');await c.task
        assert not m.history()
        await c.submit('맞아','yes-destination','thread');await c.task
        assert not m.history() and c.preview('thread')['approval']=='pending'
        await c.submit('맞아','yes-approval','thread');await c.task
        assert m.history()[0]['state']=='succeeded'
        await c.close();await m.close()
    asyncio.run(run())


def test_chat_acknowledgement_after_social_reply_is_not_drive_approval(config):
    async def run():
        m=Manager(catalog(config),FakeBridge(),ActionAI(),config['data_dir']);c=Conversation(m,None,m.ai)
        await c.submit('누리관 확인해줘','social-plan','thread');await c.task
        async def chat(*a,**k):return dict(task='chat',place_id='',nearest=False,category='',question='',reply='헤헤, 천천히 살펴보세요!')
        m.ai.interpret=chat
        await c.submit('오 좀 빠른데','social-reaction','thread');await c.task
        await c.submit('응','social-yes','thread');await c.task
        assert not m.history() and not any(op=='navigate' for op,_ in m.bridge.calls)
        await c.close();await m.close()
    asyncio.run(run())


@pytest.mark.parametrize('task',['navigate','photograph','inspect'])
def test_destination_buttons_also_require_explicit_permission(config,task):
    catalog(config);b=FakeBridge();app=create_app(config,bridge=b,ai=FakeAI())
    headers={'Authorization':'Bearer test-secret'}
    with TestClient(app) as client:
        r=client.post('/api/missions',headers=headers,json={'request_key':'button-approval','conversation_id':'buttons','place_id':'nuri','task':task})
        assert r.status_code==200 and r.json()['accepted']
        for _ in range(100):
            if not client.get('/api/state',headers=headers).json()['chat']['busy']:break
            time.sleep(.02)
        result=client.get('/api/chat?conversation_id=buttons',headers=headers).json()
        assert result['preview']['approval']=='destination_pending'
        assert not any(op in ('navigate','capture') for op,_ in b.calls)
        assert not client.get('/api/state',headers={'Authorization':'Bearer test-secret'}).json()['history']


def test_changed_estimate_updates_route_without_repeated_permission(config):
    async def run():
        m=Manager(catalog(config),FakeBridge(),ActionAI(),config['data_dir']);c=Conversation(m,None,m.ai)
        await c.submit('누리관 확인해줘','moved-start-plan','thread');await c.task
        original=c.preview('thread');m.bridge.state['pose']={'x':-2.,'y':0.,'yaw':.8}
        await c.confirm_destination('thread','moved-start-plan');await c.task
        await c.execute_plan('thread','moved-start-plan');await c.task
        reviewed=c.preview('thread')
        assert reviewed['request_key']==original['request_key']
        assert reviewed['plan']['stops']==original['plan']['stops'] and reviewed['start']['x']==-2
        with pytest.raises(ValueError):await c.execute_plan('thread','moved-start-plan')
        assert m.history()[0]['state']=='succeeded'
        await c.close();await m.close()
    asyncio.run(run())


def test_revision_button_is_persisted_as_user_reply_once(config):
    async def run():
        m=Manager(catalog(config),FakeBridge(),ActionAI(),config['data_dir']);c=Conversation(m,None,m.ai)
        await c.submit('누리관 확인해줘','button-revision-plan','thread');await c.task
        before=c.history('thread')
        with pytest.raises(ValueError):await c.revise_plan('thread','stale-plan')
        assert c.history('thread')==before
        await c.revise_plan('thread','button-revision-plan')
        history=c.history('thread')
        assert [(v['role'],v['text']) for v in history[-2:-1]]==[('user','아니요, 수정할게요.')]
        assert history[-1]['role']=='assistant' and '출발하지 않을게요' in history[-1]['text']
        await c.revise_plan('thread','button-revision-plan')
        assert c.history('thread')==history and not m.history()
        assert not any(op in ('navigate','capture') for op,_ in m.bridge.calls)
        assert not c.history('other-thread')
        await c.close()
        restored=Conversation(m,None,m.ai)
        assert restored.history('thread')==history
        await restored.close();await m.close()
    asyncio.run(run())


def test_typed_rejection_does_not_add_a_second_user_reply(config):
    async def run():
        m=Manager(catalog(config),FakeBridge(),ActionAI(),config['data_dir']);c=Conversation(m,None,m.ai)
        await c.submit('누리관 확인해줘','typed-plan','thread');await c.task
        await c.submit('아니야','typed-reject','thread');await c.task
        assert [v['text'] for v in c.history('thread') if v['role']=='user']==['누리관 확인해줘','아니야']
        await c.close();await m.close()
    asyncio.run(run())


def test_approval_button_records_user_reply_before_execution_reply(config):
    async def run():
        m=Manager(catalog(config),FakeBridge(),ActionAI(),config['data_dir']);c=Conversation(m,None,m.ai)
        await c.submit('누리관 확인해줘','button-allow','thread');await c.task
        await c.confirm_destination('thread','button-allow');await c.task
        await c.execute_plan('thread','button-allow');await c.task
        history=c.history('thread');text='맞아요, 이 계획으로 주행을 허가할게요.'
        index=next(i for i,v in enumerate(history) if v['role']=='user' and v['text']==text)
        assert history[index+1]['role']=='assistant' and '준비 상태를 확인' in history[index+1]['text']
        assert any('주행 요청을 접수' in v['text'] and v['mission_id'] for v in history[index+2:])
        with pytest.raises(ValueError):await c.execute_plan('thread','button-allow')
        assert sum(v['text']==text for v in c.history('thread'))==1
        await c.close();await m.close()
    asyncio.run(run())


def test_test_origin_refreshes_live_route_without_repeated_permission(config):
    async def run():
        m=Manager(catalog(config),FakeBridge(),ActionAI(),config['data_dir']);c=Conversation(m,None,m.ai)
        await c.submit('누리관 확인해줘','test-start-plan','thread');await c.task
        plan=c.preview('thread');plan['start_source']='test';c.save_plan('thread',plan)
        await c.confirm_destination('thread','test-start-plan');await c.task
        await c.execute_plan('thread','test-start-plan');await c.task
        reviewed=c.preview('thread')
        assert reviewed['start_source']=='live' and reviewed['approval']=='approved'
        assert reviewed['request_key']=='test-start-plan'
        assert m.history()[0]['state']=='succeeded'
        assert any(op=='plan' for op,_ in m.bridge.calls)
        await c.close();await m.close()
    asyncio.run(run())


@pytest.mark.parametrize('outcome', ['ready', 'failed', 'canceled'])
def test_approved_plan_prepares_once_and_cannot_outlive_cancel(config, outcome):
    async def run():
        b=FakeBridge();m=Manager(catalog(config),b,ActionAI(),config['data_dir'])
        entered=asyncio.Event();complete=asyncio.Event()
        class Preparation:
            task=None
            cancel_task=None
            state={'phase':'idle'}
            canceled=False
            async def prepare(self):
                async def work():
                    self.state={'phase':'localizing'};entered.set()
                    await complete.wait()
                    self.state={'phase':outcome,'message':'sensor failure'}
                    b.state['ready']=outcome=='ready'
                self.task=asyncio.create_task(work())
            async def cancel(self):
                self.canceled=True
                self.task.cancel()
                try:await self.task
                except asyncio.CancelledError:pass
                self.state={'phase':'canceled'}
        runtime=Preparation();c=Conversation(m,runtime,m.ai)
        await c.submit('누리관 확인해줘','auto-prepare','thread');await c.task
        await c.confirm_destination('thread','auto-prepare');await c.task
        b.state['ready']=False
        await c.execute_plan('thread','auto-prepare');await entered.wait()
        assert not m.history() and c.busy
        if outcome=='canceled':await c.cancel()
        else:complete.set()
        await c.task
        if outcome=='ready':
            assert m.history()[0]['state']=='succeeded'
        else:
            assert not m.history() and not any(op=='navigate' for op,_ in b.calls)
            assert c.preview('thread')['approval']=='pending'
            b.state['ready']=True
            await asyncio.sleep(0)
            assert not m.history()  # Readiness later cannot resurrect canceled work.
        assert runtime.canceled==(outcome=='canceled')
        await c.close();await m.close()
    asyncio.run(run())


def test_repeated_destination_click_joins_same_preparation_and_keeps_one_confirmation(config):
    async def run():
        b=FakeBridge();m=Manager(catalog(config),b,ActionAI(),config['data_dir'])
        complete=asyncio.Event();entered=asyncio.Event()
        class Preparation:
            task=None;state={'phase':'idle'};calls=0
            async def prepare(self,arm=True):
                assert not arm
                self.calls+=1
                async def work():
                    self.state={'phase':'localizing','message':'지도 정합 확인 중'};entered.set()
                    await complete.wait()
                    b.state.update(ready=True,pose={'x':0.,'y':0.,'yaw':0.})
                    self.state={'phase':'localized'}
                self.task=asyncio.create_task(work())
        r=Preparation();c=Conversation(m,r,m.ai)
        await c.submit('누리관 확인해줘','repeat-route','thread');await c.task
        b.state.update(ready=False,pose=None)
        await c.confirm_destination('thread','repeat-route');task=c.task;await entered.wait()
        for _ in range(3):
            assert (await c.confirm_destination('thread','repeat-route'))['in_progress']
            assert c.task is task
        with pytest.raises(ValueError):await c.confirm_destination('other','repeat-route')
        with pytest.raises(ValueError):await c.execute_plan('thread','repeat-route')
        complete.set();await task
        assert r.calls==1 and c.preview('thread')['approval']=='pending'
        assert sum(m['text']=='맞아요, 이 목적지로 경로를 계산해 주세요.' for m in c.history('thread'))==1
        assert not m.history() and not any(op=='navigate' for op,_ in b.calls)
        await c.close();await m.close()
    asyncio.run(run())


def test_repeated_drive_permission_joins_same_task_without_duplicate_approval(config):
    async def run():
        b=FakeBridge();m=Manager(catalog(config),b,ActionAI(),config['data_dir'])
        complete=asyncio.Event();entered=asyncio.Event()
        class Preparation:
            task=None;cancel_task=None;state={'phase':'idle'};calls=0
            async def prepare(self):
                self.calls+=1
                async def work():
                    self.state={'phase':'arming','message':'차량 시동 확인 중'};entered.set()
                    await complete.wait();b.state['ready']=True;self.state={'phase':'ready'}
                self.task=asyncio.create_task(work())
        r=Preparation();c=Conversation(m,r,m.ai)
        await c.submit('누리관 확인해줘','repeat-execute','thread');await c.task
        await c.confirm_destination('thread','repeat-execute');await c.task
        b.state['ready']=False
        await c.execute_plan('thread','repeat-execute');task=c.task;await entered.wait()
        assert c.preview('thread')['location_unverified']
        assert c.preview('thread')['approval']=='approved'
        for _ in range(3):
            assert (await c.execute_plan('thread','repeat-execute'))['in_progress']
            assert c.task is task
        with pytest.raises(ValueError):await c.execute_plan('other','repeat-execute')
        complete.set();await task
        assert r.calls==1 and len(m.history())==1
        assert sum(v['text']=='맞아요, 이 계획으로 주행을 허가할게요.' for v in c.history('thread'))==1
        assert sum(op=='navigate' for op,_ in b.calls)==1
        await c.close();await m.close()
    asyncio.run(run())


def test_failed_route_preparation_retains_cause_and_destination_until_explicit_retry(config):
    async def run():
        b=FakeBridge();m=Manager(catalog(config),b,ActionAI(),config['data_dir'])
        reason='주행 서비스 시작 실패: RTAB-Map 초기화 종료 (code 1)'
        class Preparation:
            task=None;state={'phase':'idle'};calls=0
            async def prepare(self,arm=True):
                assert not arm
                self.calls+=1
                self.state={'phase':'failed','message':reason}
        r=Preparation();c=Conversation(m,r,m.ai)
        await c.submit('누리관 확인해줘','retry-same-target','thread');await c.task
        stops=copy.deepcopy(c.preview('thread')['plan']['stops'])
        b.state.update(ready=False,pose=None)
        await c.confirm_destination('thread','retry-same-target');await c.task
        failed=c.preview('thread')
        assert failed['approval']=='destination_pending' and failed['plan']['stops']==stops
        assert reason in failed['route']['message'] and reason in c.state['message']
        assert c.state['phase']=='failed' and not failed['route']['legs']
        b.state.update(ready=True,pose={'x':0.,'y':0.,'yaw':0.})
        await asyncio.sleep(0)
        assert r.calls==1 and not m.history() and not any(op=='plan' for op,_ in b.calls)
        await c.confirm_destination('thread','retry-same-target');await c.task
        assert c.preview('thread')['approval']=='pending'
        assert c.preview('thread')['plan']['stops']==stops and not m.history()
        await c.close();await m.close()
    asyncio.run(run())


def test_replan_stopped_mission_gets_new_review_from_current_pose(config):
    async def run():
        bridge = FakeBridge()
        manager = Manager(catalog(config), bridge, ActionAI(), config['data_dir'])
        chat = Conversation(manager, None, manager.ai)
        await chat.submit('누리관 확인해줘', 'original', 'thread')
        await chat.task
        await chat.confirm_destination('thread', 'original')
        await chat.task
        previous = chat.preview('thread')
        previous.update(approval='approved', mission_id='canceled-mission')
        chat.save_plan('thread', previous)
        manager.persist({'id':'canceled-mission', 'request_key':'execution', 'state':'canceled'})
        bridge.state['pose'] = {'x':1., 'y':0., 'yaw':0.}
        review = chat.review_id(previous)
        bridge.state['external_goal'] = True
        with pytest.raises(ValueError):
            await chat.replan_stopped_mission('thread', 'original', review)
        bridge.state['external_goal'] = False
        requested = await chat.replan_stopped_mission('thread', 'original', review)
        await chat.task
        assert await chat.replan_stopped_mission('thread', 'original', review) == requested
        fresh = chat.preview('thread')
        assert fresh['request_key'] != 'original' and fresh['approval'] == 'pending'
        assert fresh['start'] == bridge.state['pose'] and fresh['plan']['target_id'] == previous['plan']['target_id']
        assert chat.review_id(fresh) != review and not fresh.get('mission_id')
        assert not any(op == 'navigate' for op, _ in bridge.calls)
        await chat.close()
        await manager.close()
    asyncio.run(run())
