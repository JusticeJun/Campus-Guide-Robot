import asyncio
import json
import pytest
from campus_mission.plan_preview import preview_plan
from campus_mission.manager import Manager
from test_mission import catalog, config, FakeAI, FakeBridge


@pytest.mark.parametrize('pose_case',['fresh','fresh_unarmed','stale','named_origin','equal_distance'])
def test_nearest_facility_binds_or_offers_reviewed_targets_without_preparing(config,pose_case):
    from campus_mission.catalog import Place, Pose
    from campus_mission.conversation import Conversation
    class NearestAI(FakeAI):
        model_dialogue=True
        async def interpret(self,text,places,history=None):
            return {'task':'photograph','category':'cafe','place_id':'','nearest':True,'question':text,'reply':'시설을 확인해 볼게요.'}

    async def scenario():
        c=catalog(config)
        far=1 if pose_case=='equal_distance' else 3
        for name,x in [('far',far),('near',-1)]:
            c.save(Place(id=name,name=name,category='cafe',observation_pose=Pose(x=x,y=0,yaw=0)))
        b=FakeBridge()
        if pose_case=='stale':b.state.update(status_monotonic=1.,pose_valid=True)
        if pose_case=='fresh_unarmed':b.state.update(ready=False,pose_valid=True)
        m=Manager(c,b,NearestAI(),config['data_dir'])
        conv=Conversation(m,None,m.ai)
        text=('누리관에서 ' if pose_case=='named_origin' else '')+'가장 가까운 카페에 가서 사진 한 장 찍어줘'
        await conv.submit(text,'nearest-request','thread')
        await conv.task
        view=conv.map_view('thread')
        if pose_case in ('fresh','fresh_unarmed'):
            preview=view['preview']
            assert not view['clarification'] and preview['decision']['place_id']=='near'
            assert preview['decision']['nearest'] is False and preview['decision']['nearest_comparison']['distance_m']==1
            assert '직선으로 약 1.0 m' in conv.history('thread')[-1]['text']
        else:
            pending=view['clarification']
            assert not view['preview'] and {p['id'] for p in pending['options']}=={'near','far'}
            assert bool('pin_distance_m' in pending['options'][0])==(pose_case=='equal_distance')
            assert all(p['position'] for p in pending['options'])
            await conv.submit('이 곳에서 촬영해줘','choose-far','thread',choice={'clarification_id':pending['id'],'choice_id':'far'})
            await conv.task
            preview=conv.map_view('thread')['preview']
            assert preview and preview['decision']['place_id']=='far' and not preview['decision']['nearest']
        assert preview['decision']['task']=='photograph' and preview['plan']['photo_count']==1
        assert preview['approval']=='destination_pending' and not preview['route']['legs']
        assert not m.history() and not b.calls
        await conv.close();await m.close()
    asyncio.run(scenario())


def test_unknown_origin_never_uses_recorded_frames_or_operator_coordinates(config):
    async def scenario():
        c=catalog(config);b=FakeBridge();b.state.update(connected=False,map_match=False,pose=None)
        m=Manager(c,b,FakeAI(),config['data_dir'])
        d={'task':'navigate','place_id':'nuri'}
        r=await preview_plan(m,d,'누리관으로 가줘')
        assert r['start'] is None and r['route']['status']=='waiting_for_location' and r['plan']['stops']
        with c.semantic.connect() as db:
            db.execute('INSERT INTO frames(node_id,pose) VALUES (?,?)',(1,json.dumps({'x':0,'y':0,'yaw':1.})))
        async def route(c,start,stops):
            pytest.fail('No live location: planner must not be called')
        r=await preview_plan(m,d,'누리관으로 가줘',route_builder=route)
        assert r['start_source']=='unknown' and r['start'] is None and r['route']['legs']==[] and not b.calls
        with pytest.raises(ValueError,match='현재 위치'):
            await preview_plan(m,d,'이동',start={'x':0.,'y':0.,'yaw':0.})
        b.state.update(connected=True,map_match=True,pose={'x':1.,'y':-1.,'yaw':.7})
        async def live_route(c,start,stops):
            assert start==b.state['pose']
            return {'status':'planned','legs':[]}
        r=await preview_plan(m,d,'이동',route_builder=live_route)
        assert r['start_source']=='live' and r['start']==b.state['pose']
        await m.close()
    asyncio.run(scenario())


def test_route_failure_preserves_poses_without_fabricating_line(config):
    async def scenario():
        m=Manager(catalog(config),FakeBridge(),FakeAI(),config['data_dir'])
        async def fail(*args):raise ValueError('Ackermann 회전 불가')
        r=await preview_plan(m,{'task':'navigate','place_id':'nuri'},'이동',route_builder=fail)
        assert r['route']['status']=='failed' and r['route']['legs']==[] and r['plan']['stops']
        await m.close()
    asyncio.run(scenario())


def test_plan_signature_changes_when_destination_changes(config):
    from campus_mission.plan_preview import planning_signature
    c=catalog(config);before=planning_signature(c)
    p=c.places['nuri'].model_copy(deep=True);p.observation_pose.x+=.5;c.save(p)
    assert planning_signature(c)!=before


def test_cached_static_route_does_not_evict_warm_text_model(config,monkeypatch):
    from campus_mission import plan_preview as module
    async def scenario():
        events=[]
        async def before():events.append('reserve')
        async def worker(*args):events.append('worker');return {'status':'planned','legs':[]}
        monkeypatch.setattr(module,'_static_route',worker);module._routes.clear()
        c=catalog(config);start={'x':0,'y':0,'yaw':0};stops=[{'pose':{'x':1,'y':1,'yaw':1}}]
        await module.static_route(c,start,stops,before_spawn=before)
        r=await module.static_route(c,start,stops,before_spawn=before)
        assert events==['reserve','worker'] and r['cached']
    asyncio.run(scenario())



def test_saved_offline_routes_are_retired_without_losing_destinations(config):
    from campus_mission.conversation import Conversation
    m=Manager(catalog(config),FakeBridge(),FakeAI(),config['data_dir']);chat=Conversation(m,None,m.ai)
    for source in ('recorded','operator'):
        stops=[{'pose':{'x':1,'y':1,'yaw':0}}]
        chat.save_plan('old',{'start_source':source,'start':{'x':0,'y':0,'yaw':0},'approval':'pending',
            'plan':{'stops':stops},'route':{'status':'planned','legs':[{}]}})
        plan=chat.preview('old')
        assert plan['plan']['stops']==stops and plan['start'] is None and plan['route']['legs']==[]
        assert plan['approval']=='revision_requested' and plan['route']['status']=='waiting_for_location'
    asyncio.run(chat.close());asyncio.run(m.close())


def test_http_request_rejects_operator_origin():
    from campus_mission.app import ChatRequest
    from pydantic import ValidationError
    with pytest.raises(ValidationError):
        ChatRequest(text='카페 확인',request_key='reject-start',start={'x':1,'y':2,'yaw':0})
    assert ChatRequest(text='카페 확인',request_key='old-null-start',start=None).start is None


def test_unverified_live_tf_is_not_an_origin_and_old_route_is_retired(config):
    from campus_mission.plan_preview import planning_start
    from campus_mission.conversation import Conversation, origin_correction
    b=FakeBridge();m=Manager(catalog(config),b,FakeAI(),config['data_dir']);c=Conversation(m,None,m.ai)
    stops=[{'pose':{'x':1,'y':1,'yaw':0}}]
    for change in ({'ready':False}, {'pose':{'x':2,'y':0,'yaw':0}}):
        b.state.update(ready=True,pose={'x':0,'y':0,'yaw':0})
        c.save_plan('old',{'start_source':'live','start':b.state['pose'].copy(),'approval':'pending',
            'plan':{'stops':stops},'route':{'status':'planned','legs':[{}]}})
        b.state.update(change)
        if not b.state['ready']:assert planning_start(m)[0] is None
        plan=c.preview('old')
        assert plan['plan']['stops']==stops
        if not b.state['ready']:
            assert plan['location_unverified'] and plan['approval']=='pending'
        else:
            assert plan['start'] is None and plan['route']['legs']==[]
            assert plan['approval']=='destination_pending'
    assert origin_correction('시작점이 다르잖아')
    assert origin_correction('로봇 위치가 잘못됐어')
    assert not origin_correction('목적지가 다르잖아')
    asyncio.run(c.close());asyncio.run(m.close())


def test_explicit_test_origin_overrides_preview_only(config,monkeypatch):
    from campus_mission.plan_preview import planning_start
    m=Manager(catalog(config),FakeBridge(),FakeAI(),config['data_dir'])
    original=m.bridge.state['pose'].copy()
    monkeypatch.setenv('CAMPUS_PLAN_TEST_ORIGIN','0,0,0')
    pose,source,_=planning_start(m)
    assert pose==original and source=='live'
    assert m.bridge.state['pose']==original and not m.bridge.calls
    m.bridge.state.update(ready=False,pose=None)
    assert planning_start(m) == (None,'unknown',None)
    m.bridge.mode='preview'
    pose,source,_=planning_start(m)
    assert pose=={'x':0,'y':0,'yaw':0} and source=='test'
    asyncio.run(m.close())


def test_busy_dialogue_does_not_keep_old_origin_visible_after_external_movement(config):
    from campus_mission.conversation import Conversation
    async def run():
        b=FakeBridge();m=Manager(catalog(config),b,FakeAI(),config['data_dir']);c=Conversation(m,None,m.ai)
        c.save_plan('busy', {'request_key':'pending','start_source':'live','start':b.state['pose'].copy(),
            'approval':'approved','plan':{'stops':[{'pose':{'x':1.,'y':1.,'yaw':0.}}]},
            'route':{'status':'planned','legs':[{'path':[b.state['pose'].copy()]}]}})
        c.begin_operation('busy','pending','execute')
        pending=asyncio.Event();c.task=asyncio.create_task(pending.wait())
        b.state['pose']={'x':3.,'y':-2.,'yaw':1.}
        shown=c.preview('busy')
        assert shown['location_unverified'] and shown['approval']=='approved'
        assert shown['plan']['stops'][0]['pose']['x']==1.
        pending.set();await c.task
        refreshed=c.preview('busy')
        assert refreshed['start'] is None and refreshed['route']['legs']==[]
        assert refreshed['approval']=='destination_pending'
        await c.close();await m.close()
    asyncio.run(run())


def test_operator_position_correction_clears_old_route_and_requests_fresh_evidence(config):
    from campus_mission.conversation import Conversation
    from campus_mission.location_readiness import display_state
    async def run():
        class DisputedBridge(FakeBridge):
            async def call(self, op, **kwargs):
                result=await super().call(op, **kwargs)
                if op=='invalidate_position':self.state.update(pose_valid=False,pose=None)
                return result
        b=DisputedBridge();m=Manager(catalog(config),b,FakeAI(),config['data_dir']);c=Conversation(m,None,m.ai)
        stops=[{'pose':{'x':1.,'y':1.,'yaw':0.}}]
        c.save_plan('thread', {'request_key':'previous','start_source':'live','start':b.state['pose'].copy(),
            'approval':'pending','plan':{'stops':stops},'route':{'status':'planned','legs':[{}]}})
        await c.submit('현재 위치가 잘못됐어','position-correction','thread');await c.task
        plan=c.preview('thread')
        assert c.state['phase']=='completed'
        assert plan['start'] is None and plan['route']['legs']==[] and plan['plan']['stops']==stops
        assert display_state(b.state)['pose'] is None
        assert [op for op,_ in b.calls]==['invalidate_position']
        assert '목적지는 그대로' in c.history('thread')[-1]['text']
        await c.close();await m.close()
    asyncio.run(run())


@pytest.mark.parametrize('parking',[False,True])
def test_partial_region_route_never_drops_required_parking_exit(config,monkeypatch,parking):
    from campus_mission import parking_policy
    async def scenario():
        m=Manager(catalog(config),FakeBridge(),FakeAI(),config['data_dir'])
        plan={'target_name':'선택 영역','source':'user_map_region','samples':[(1,1),(2,1),(3,1)],
              'observation_task':{},'sample_coverage':1.,
              'stops':[{'pose':{'x':x,'y':1.,'yaw':0.},'sample_ids':[x-1]} for x in (1,2,3)]}
        if parking:plan['departure']={'required':True}
        monkeypatch.setattr(m,'observation_plan',lambda *args:plan)
        monkeypatch.setattr(parking_policy,'add_departure',lambda c,p,*args,**kwargs:p)
        async def incomplete(*args):
            return {'status':'failed','legs':[{'stop':1,'path':[{'x':0,'y':0,'yaw':0},{'x':1,'y':1,'yaw':0}]}]}
        result=await preview_plan(m,{'task':'inspect','place_id':'nuri'},'이 영역 확인',route_builder=incomplete)
        if parking:
            assert result['route']['status']=='failed' and len(result['plan']['stops'])==3
        else:
            assert result['route']['status']=='planned' and result['route']['partial']
            assert len(result['plan']['stops'])==1 and result['plan']['unobserved_sample_ids']==[1,2]
            assert result['plan']['sample_coverage']==pytest.approx(1/3)
        await m.close()
    asyncio.run(scenario())


@pytest.mark.parametrize('cancel', [False, True])
def test_initial_live_search_continues_on_snapshot_until_result_or_cancel(config, monkeypatch, cancel):
    from campus_mission import plan_preview as preview

    async def scenario():
        bridge = FakeBridge()
        manager = Manager(catalog(config), bridge, FakeAI(), config['data_dir'])
        start = bridge.state['pose']
        stops = [{'pose': {**start, 'x': x}} for x in (1., 2., 3.)]
        snapshot = {'data': bytes([254, 0])}
        entered, release = asyncio.Event(), asyncio.Event()

        async def call(op, **kwargs):
            if op == 'planning_costmap':
                return snapshot
            assert op == 'plan' and kwargs['preflight'] and kwargs['timeout'] is None
            return [start,stops[0]['pose']] if kwargs['pose'] == stops[0]['pose'] else []

        async def extended(catalog, origin, remaining, costs):
            assert origin == stops[0]['pose'] and remaining == stops[1:] and costs is snapshot
            entered.set()
            await release.wait()
            return {'status':'planned','static_only':False,'legs':[
                {'stop':i+1,'path':[stops[i]['pose'],stop['pose']], 'length_m':1.}
                for i,stop in enumerate(remaining)]}

        bridge.call = call
        monkeypatch.setattr(preview,'_static_route',extended)
        plan = {'plan':{'stops':stops},'approval':'destination_confirmed'}
        task = asyncio.create_task(preview.route_preview(manager,plan))
        await asyncio.wait_for(entered.wait(),2)
        assert not task.done() and plan['approval'] == 'destination_confirmed'
        if cancel:
            task.cancel()
            with pytest.raises(asyncio.CancelledError):
                await task
        else:
            release.set()
            result = await task
            assert [leg['stop'] for leg in result['route']['legs']] == [1,2,3]
            assert result['route']['status'] == 'planned' and not result['route']['static_only']
        assert not manager.history()
        await manager.close()

    asyncio.run(scenario())


def test_viewpoints_wait_for_location_and_replan_after_localization(config):
    from campus_mission.plan_preview import route_preview
    async def run():
        bridge=FakeBridge()
        manager=Manager(catalog(config),bridge,FakeAI(),config['data_dir'])
        decision=dict(task='inspect',place_id='nuri',question='입구 상태를 확인해줘')
        bridge.state.update(map_match=False,pose=None)
        review=await preview_plan(manager,decision,decision['question'],compute_route=False)
        pending=review['plan']
        assert pending['views_pending_location'] and pending['stops']==[] and 'capture_track' not in pending
        assert set(pending['destination_pin'])=={'x','y'} and review['start'] is None
        loc=dict(x=0.,y=0.,yaw=0.)
        bridge.state.update(map_match=True,ready=True,pose=loc)
        async def build(c,start,stops):
            assert start==loc and stops
            return {'status':'planned','legs':[]}
        await route_preview(manager,review,route_builder=build)
        assert review['start']==loc and not review['plan'].get('views_pending_location')
        assert review['plan']['target_id']==pending['target_id'] and review['plan']['stops']
        assert not bridge.calls
        await manager.close()
    asyncio.run(run())
