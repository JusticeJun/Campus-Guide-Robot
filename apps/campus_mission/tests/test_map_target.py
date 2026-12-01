"""Map input fixes destination XY or exploration scope, never execution permission."""
import asyncio
from copy import deepcopy
import math

import pytest
from pydantic import ValidationError
from test_mission import catalog, config, FakeBridge, FakeAI
from test_semantic import calibrated
from campus_mission.app import ChatRequest
from campus_mission.semantic import ObservationPlanner
from campus_mission.plan_preview import route_preview
from campus_mission.manager import Manager
from campus_mission.conversation import Conversation


def test_point_planning_centers_camera_without_creating_verified_feature(config):
    c=calibrated(catalog(config));planner=ObservationPlanner(c)
    before=c.semantic.features()
    plan=planner.plan_point({'x':0.,'y':0.},question='자판기 상황 확인')
    pose=plan['stops'][0]['pose']
    assert math.hypot(pose['x'],pose['y'])>1.5
    assert planner.free(pose['x'],pose['y'])
    assert plan['stops'][0]['view_quality']['image_center_error_deg']<1
    assert plan['observation_task']['coverage_scope']=='user_selected_point_only'
    assert plan['observation_task']['references']==[]
    assert plan['source']=='user_map_target' and c.semantic.features()==before


@pytest.mark.parametrize('point,occupancy',[({'x':1000,'y':0},0),({'x':0,'y':0},-1),({'x':0,'y':0},100)])
def test_unsupported_target_never_becomes_goal(config,point,occupancy):
    c=calibrated(catalog(config));c.occupancy[:,:]=occupancy
    with pytest.raises(ValueError):ObservationPlanner(c).plan_point(point)


def test_unknown_line_of_sight_is_not_relaxed_for_user_point(config):
    c=calibrated(catalog(config));c.occupancy[:,:]=-1
    c.occupancy[48:53,48:53]=0
    with pytest.raises(ValueError):ObservationPlanner(c).plan_point({'x':0,'y':0})


@pytest.mark.parametrize('value',[float('nan'),float('inf'),float('-inf')])
def test_nonfinite_and_extra_pose_fields_are_rejected(value):
    with pytest.raises(ValidationError):
        ChatRequest(text='여기 확인',request_key='finite-test',map_target=dict(x=value,y=0,map_fingerprint='a'*64,context_id='request'))
    with pytest.raises(ValidationError):
        ChatRequest(text='여기 확인',request_key='yaw-test',map_target=dict(x=0,y=0,yaw=0,map_fingerprint='a'*64,context_id='request'))


class UncertainAI(FakeAI):
    async def interpret(self,text,places,history=None):
        return dict(task='clarify',place_id='',question='',reply='어디인지 조금 더 알려주시겠어요?')


async def locate_review(manager, review):
    """Resolve the reviewed geometry after the mock rover reports its position."""
    assert review['start'] is None and review['plan']['views_pending_location']
    assert review['plan']['stops'] == []
    located = deepcopy(review)
    before = manager.bridge.state.copy()

    async def route(catalog, start, stops):
        assert stops and start == manager.bridge.state['pose']
        return {'status': 'planned', 'legs': []}

    try:
        manager.bridge.state.update(connected=True, map_match=True, ready=True,
                                    pose={'x': 0., 'y': 0., 'yaw': 0.})
        await route_preview(manager, located, route_builder=route)
    finally:
        manager.bridge.state.update(before)
    assert located['route']['status'] == 'planned'
    return located['plan']


def test_conversation_clarify_click_refine_reclick_failed_replacement(config):
    async def run():
        c=calibrated(catalog(config));b=FakeBridge()
        # No location or drive readiness. No bridge call should be needed.
        b.state.update(connected=False,map_match=False,ready=False,pose=None)
        m=Manager(c,b,UncertainAI(),config['data_dir']);chat=Conversation(m,None,m.ai)
        await chat.submit('여기 입구가 막혔는지 확인해줘','map-original','thread');await chat.task
        ctx=chat.map_context('thread');assert ctx and ctx['task']=='inspect'
        point=dict(x=0.,y=0.,map_fingerprint=c.fingerprint,context_id=ctx['id'])
        for bad in ({**point,'map_fingerprint':'a'*64},{**point,'context_id':'old-request'}):
            with pytest.raises(ValueError):await chat.submit('여기','bad-target','thread',map_target=bad)
        with pytest.raises(ValueError):await chat.submit('여기','other-thread','other',map_target=point)
        await chat.submit('표시한 대상 확인','map-click-one','thread',map_target=point);await chat.task
        plan=chat.preview('thread')
        assert plan['plan']['source']=='user_destination' and plan['plan']['user_destination']=={'x':0,'y':0}
        assert '막혔는지' in plan['decision']['question']
        assert plan['start'] is None and plan['route']['status']=='awaiting_destination'
        assert plan['approval']=='destination_pending' and not m.history() and not b.calls
        with pytest.raises(ValueError):await chat.execute_plan('thread',plan['request_key'])
        # Destination confirmation cannot manufacture a missing live origin.
        await chat.confirm_destination('thread',plan['request_key']);await chat.task
        unavailable=chat.preview('thread')
        assert unavailable['approval']=='destination_pending' and unavailable['route']['status']=='failed'
        assert '현재 위치' in unavailable['route']['message'] and not m.history() and not b.calls
        await chat.submit('대상이 화면 가운데에 오게 확인해줘','map-refine','thread');await chat.task
        refined=chat.preview('thread')
        assert refined['request_key']=='map-refine' and refined['decision']['map_target']=={'x':0,'y':0}
        assert refined['approval']=='destination_pending' and refined['route']['status']=='awaiting_destination'
        assert refined['plan']['observation_task']['max_camera_distance_m']==8
        assert refined['plan']['destination_pin'] == {'x': 0., 'y': 0.}
        located = await locate_review(m, refined)
        assert located['stops'][0]['pose']['x'] == 0 and located['stops'][0]['pose']['y'] == 0
        with pytest.raises(ValueError):await chat.submit('옛 표시','map-stale','thread',map_target=point)
        ctx=chat.map_context('thread')
        point.update(x=.8,context_id=ctx['id'])
        await chat.submit('표시 위치 변경','map-click-two','thread',map_target=point);await chat.task
        changed=chat.preview('thread')
        assert changed['plan']['user_destination']=={'x':.8,'y':0}
        assert changed['approval']=='destination_pending' and changed['route']['status']=='awaiting_destination'
        with pytest.raises(ValueError):await chat.execute_plan('thread','map-click-two')
        # A failed replacement revokes approval, retains the old geometry,
        # and still offers a fresh map input instead of losing the objective.
        point.update(x=999,context_id=chat.map_context('thread')['id'])
        await chat.submit('잘못 찍은 점','map-bad-point','thread',map_target=point);await chat.task
        assert chat.preview('thread')['approval']=='revision_requested'
        assert chat.map_context('thread')['id']=='map-bad-point'
        assert '선택한 도착점' in chat.history('thread')[-1]['text']
        assert not m.history() and not b.calls
        await chat.close();await m.close()
    asyncio.run(run())


def test_map_goal_requires_explicit_approval_and_uses_reviewed_pose(config):
    async def run():
        c=calibrated(catalog(config));b=FakeBridge()
        m=Manager(c,b,UncertainAI(),config['data_dir']);m.require_approval=True
        chat=Conversation(m,None,m.ai)
        await chat.submit('저기 입구를 확인해줘','live-original','thread');await chat.task
        point=dict(x=0.,y=0.,map_fingerprint=c.fingerprint,context_id=chat.map_context('thread')['id'])
        await chat.submit('표시한 대상 확인','live-point','thread',map_target=point);await chat.task
        plan=chat.preview('thread')
        assert plan['approval']=='destination_pending' and plan['route']['status']=='awaiting_destination'
        assert plan['start']==b.state['pose'] and not any(op in ('navigate','capture') for op,_ in b.calls)
        with pytest.raises(ValueError):await chat.execute_plan('thread','live-point')
        await chat.confirm_destination('thread','live-point');await chat.task
        reviewed=chat.preview('thread')
        assert reviewed['approval']=='pending' and reviewed['route']['status']=='planned'
        assert reviewed['plan']['user_destination']=={'x':0.,'y':0.}
        # A newly placed pin revokes the reviewed route and requires its own
        # destination confirmation before a separate driving approval.
        replacement=dict(x=.8,y=0.,map_fingerprint=c.fingerprint,context_id=chat.map_context('thread')['id'])
        await chat.submit('목적지 위치 변경','live-replacement','thread',map_target=replacement);await chat.task
        plan=chat.preview('thread')
        assert plan['approval']=='destination_pending' and plan['route']['status']=='awaiting_destination'
        assert plan['plan']['user_destination']=={'x':.8,'y':0.}
        with pytest.raises(ValueError):await chat.execute_plan('thread','live-point')
        with pytest.raises(ValueError):await chat.execute_plan('thread','live-replacement')
        assert not m.history() and not any(op in ('navigate','capture') for op,_ in b.calls)
        await chat.confirm_destination('thread','live-replacement');await chat.task
        plan=chat.preview('thread')
        assert plan['approval']=='pending' and plan['route']['status']=='planned'
        pose=plan['plan']['stops'][0]['pose']
        await chat.execute_plan('thread','live-replacement');await chat.task
        assert [args['pose'] for op,args in b.calls if op=='navigate']==[pose]
        assert chat.map_context('thread') is None
        assert m.history()[0]['state']=='succeeded'
        await chat.close();await m.close()
    asyncio.run(run())


def test_rectangle_generates_multiple_safe_observation_stops(config):
    from shapely.geometry import Point,Polygon
    c=calibrated(catalog(config));planner=ObservationPlanner(c)
    geometry={'kind':'rectangle','points':[(-3,-3),(3,-3),(3,3),(-3,3)]}
    plan=planner.plan_region(geometry,question='선택한 구간의 빈자리를 확인해줘')
    assert plan['source']=='user_map_region' and len(plan['stops'])>=2
    assert plan['observation_task']['coverage_scope']=='user_selected_region_known_ground'
    polygon=Polygon(geometry['points'])
    for stop in plan['stops']:
        p=stop['pose'];assert polygon.covers(Point(p['x'],p['y'])) and planner.free(p['x'],p['y'])
    assert set().union(*(set(s['sample_ids']) for s in plan['stops']))==set(range(len(plan['samples'])))
    assert not c.semantic.features()


def test_same_rectangle_uses_entrance_or_whole_area_according_to_request(config):
    from shapely.geometry import Point,Polygon
    c=calibrated(catalog(config))
    planner=ObservationPlanner(c)
    bounds={'kind':'rectangle','points':[(-4,-4),(4,-4),(4,4),(-4,4)]}
    focused=planner.plan_region(bounds,question='혼잡도 확인',source_text='누리관 입구 쪽을 위주로 사람이 많은지 확인해줘')
    spread=planner.plan_region(bounds,question='혼잡도 확인',source_text='이 영역 전체를 고르게 살펴봐줘')
    assert focused['observation_task']['region_subject']=={'scope':'focus','name':'누리관'}
    assert spread['observation_task']['region_subject']=={'scope':'area'}
    assert len(focused['samples']) < len(spread['samples'])
    assert [s['pose'] for s in focused['stops']] != [s['pose'] for s in spread['stops']]
    for plan in (focused,spread):
        poses=[s['pose'] for s in plan['stops']]
        assert len(poses)>=2
        assert all(Polygon(bounds['points']).covers(Point(p['x'],p['y'])) and planner.free(p['x'],p['y']) for p in poses)
    limited=planner.plan_region(bounds,question='전체를 살펴봐',photo_quantity={'scope':'total','count':2})
    assert len(limited['stops'])==2


@pytest.mark.parametrize('points',[
    [(0,0),(2,2),(0,2),(2,0)],  # crossed
    [(0,0),(.1,0),(.1,.1),(0,.1)],  # too small
    [(0,0),(40,0),(40,30),(0,30)],  # too large
    [(0,0),(0,0),(2,2),(0,2)],  # duplicate
    [(0,0),(3,0),(2,2),(0,2)],  # not a rectangle
])
def test_rectangle_validation_rejects_invalid_shapes(points):
    from campus_mission.map_target import MapTargetInput
    with pytest.raises(ValidationError):
        MapTargetInput(kind='rectangle',points=points,map_fingerprint='a'*64,context_id='test')


def test_polygon_tool_is_not_accepted():
    from campus_mission.map_target import MapTargetInput
    with pytest.raises(ValidationError):
        MapTargetInput(kind='polygon',points=[(0,0),(3,0),(3,3),(0,3)],map_fingerprint='a'*64,context_id='test')


def test_rectangle_unknown_ground_is_excluded_and_reported(config):
    c=calibrated(catalog(config));c.occupancy[:,:]=-1
    with pytest.raises(ValueError,match='확인된 지면'):
        ObservationPlanner(c).plan_region({'kind':'rectangle','points':[(-3,-3),(3,-3),(3,3),(-3,3)]})
    c.occupancy[:,:]=0;c.occupancy[48:52,48:52]=-1
    plan=ObservationPlanner(c).plan_region({'kind':'rectangle','points':[(-3,-3),(3,-3),(3,3),(-3,3)]})
    assert plan['excluded_sample_count']>0 and plan['observation_task']['coverage_scope']=='user_selected_region_known_ground'


def test_rectangle_conversation_keeps_scope_and_can_be_replaced_with_point(config):
    async def run():
        c=calibrated(catalog(config));b=FakeBridge();b.state.update(connected=False,map_match=False,ready=False,pose=None)
        m=Manager(c,b,UncertainAI(),config['data_dir']);chat=Conversation(m,None,m.ai)
        await chat.submit('이 구간에 빈자리가 있는지 확인해줘','region-original','thread');await chat.task
        region=dict(kind='rectangle',points=[(-3,-3),(3,-3),(3,3),(-3,3)],map_fingerprint=c.fingerprint,context_id=chat.map_context('thread')['id'])
        await chat.submit('이 구간을 살펴봐','region-click','thread',map_target=region);await chat.task
        plan=chat.preview('thread')
        assert plan['plan']['user_region']['kind'] == 'rectangle'
        located = await locate_review(m, plan)
        assert list(map(tuple, located['user_region']['points'])) == region['points']
        assert len(located['stops']) >= 2
        assert '빈자리' in plan['decision']['question'] and '구간' in plan['decision']['question']
        assert plan['approval']=='destination_pending' and plan['route']['status']=='awaiting_destination' and not b.calls
        with pytest.raises(ValueError):await chat.execute_plan('thread','region-click')
        point=dict(x=0,y=0,map_fingerprint=c.fingerprint,context_id=chat.map_context('thread')['id'])
        await chat.submit('이 지점만 확인','replace-region','thread',map_target=point);await chat.task
        plan=chat.preview('thread');assert plan['plan']['source']=='user_destination'
        assert 'user_region' not in plan['plan'] and '좌표에 도착' in plan['decision']['question']
        assert plan['approval']=='destination_pending' and plan['route']['status']=='awaiting_destination'
        with pytest.raises(ValueError):await chat.execute_plan('thread','replace-region')
        assert not m.history() and not b.calls
        await chat.close();await m.close()
    asyncio.run(run())


def test_destination_preserves_exact_xy_and_faces_grounded_target(config):
    from test_semantic import feature
    c=calibrated(catalog(config));door=c.semantic.save(feature())
    planner=ObservationPlanner(c);before=c.semantic.features()
    point={'x':-2.1234567,'y':.1234567}
    plan=planner.plan_destination(point,reference={'samples':[[0,0]],'references':[{'id':door.id}]})
    pose=plan['stops'][0]['pose']
    assert (pose['x'],pose['y'])==(point['x'],point['y'])
    assert plan['stops'][0]['view_quality']['image_center_error_deg']<1
    assert plan['source']=='user_destination' and c.semantic.features()==before
    with pytest.raises(ValueError,match='새 도착점'):
        planner.plan_destination(point,view_adjustment='조금 더 가까이')


def test_navigation_destination_needs_no_camera_and_never_shifts_blocked_point(config):
    c=catalog(config);planner=ObservationPlanner(c)
    point={'x':1.1234567,'y':1.2345678}
    plan=planner.plan_destination(point,start={'x':0,'y':0,'yaw':0},task_type='navigate')
    assert plan['stops'][0]['pose']=={**point,'yaw':math.atan2(point['y'],point['x'])}
    c.occupancy[:,:]=-1;c._semantic_clearance=None
    with pytest.raises(ValueError,match='안전하게 설 공간'):
        ObservationPlanner(c).plan_destination(point,task_type='navigate')


def test_area_limit_accepts_1000_and_http_error_is_friendly(config):
    from fastapi.testclient import TestClient
    from campus_mission.app import create_app
    from campus_mission.map_target import MapTargetInput
    base=dict(kind='rectangle',map_fingerprint='a'*64,context_id='test')
    for width in (30,40):
        MapTargetInput(**base,points=[(0,0),(width,0),(width,25),(0,25)])
    catalog(config);b=FakeBridge()
    with TestClient(create_app(config,bridge=b,ai=UncertainAI())) as client:
        client.headers['Authorization']='Bearer test-secret'
        response=client.post('/api/requests',json=dict(text='이 영역 확인해줘',request_key='oversize',
            map_target={**base,'points':[(0,0),(40.01,0),(40.01,25),(0,25)]}))
        assert response.status_code==422
        assert response.json()=={'detail':'선택한 영역이 너무 넓어서 한 번에 살펴보기 어려워요. 조금 작게 나눠서 선택해 주세요.'}
        assert not b.calls
