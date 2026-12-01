import asyncio
import math

import pytest
from campus_mission.view_selection import select_views
from campus_mission.relative_location import described_plan
from campus_mission.parking_policy import validate_aisle_leg
from campus_mission.manager import Manager
from test_mission import catalog, config, FakeBridge
from test_semantic import calibrated


class Model:
    llm = 'test-language-model'
    enabled = True

    def __init__(self, spacing):
        self.spacing = spacing

    async def choose_inspection_views(self, facts, schema):
        assert facts['rover']['length_m'] > facts['rover']['width_m'] > 0
        assert facts['rover']['horizontal_fov_deg'] > 0
        return {'selection':[self.spacing], 'review_percentages':[40,85], 'reply':'지도에 표시한 구간이 맞나요?'}


@pytest.mark.parametrize('spacing,count', [(1.5,9),(3.,5)])
def test_model_changes_capture_positions_on_same_track(config,spacing,count):
    current=calibrated(catalog(config))
    stops=[{'pose':{'x':x,'y':0.,'yaw':0.},'sample_ids':[]} for x in (0.,12.)]
    plan={'capture_track':{'length_m':12.},'target_name':'산책로','stops':stops,'samples':[],
          'observation_task':{'objective':'통행 상태','minimum_camera_distance_m':1.5,'max_camera_distance_m':8.}}
    asyncio.run(select_views(Model(spacing),current,plan,'산책로가 막혔는지 봐줘'))
    assert len(plan['capture_track']['frames'])==count
    assert len(plan['stops'])==2 and plan['capture_track']['frames'][-1]['pose']==stops[-1]['pose']
    with pytest.raises(ValueError):
        validate_aisle_leg(plan,1,[{'x':0,'y':0},{'x':4,'y':2},{'x':12,'y':0}])


def test_unregistered_location_and_gaze_come_from_model(config):
    async def run():
        current=calibrated(catalog(config))
        current.display.update(rotation_deg=-90,labels=[{'name':'동관','x':0,'y':-2},{'name':'서관','x':0,'y':2}])
        class SpatialModel(Model):
            async def map_proposal(self, facts,schema,guidance):
                if 'located' in schema['properties']:
                    return {'located':True,'reference':'동관','toward':'서관','fraction':.5,
                            'right_offset_m':0.,'up_offset_m':0.,'radius_m':2.,'name':'두 건물 사이'}
                key,dx,dy,kind,headings = facts['positions'][0]
                assert facts['center']==[0,0] and 0 in headings
                return {'mode':'stops','views':[{'position':key,'look':0}],'reply':'이 위치가 맞나요?'}
        m=Manager(current,FakeBridge(),SpatialModel(0),config['data_dir'])
        plan=await described_plan(m,{'task':'inspect'},'동관과 서관 중간에서 바닥을 봐줘')
        assert plan['source']=='model_map_region' and not m.bridge.calls
        pose=plan['stops'][0]['pose']
        assert math.hypot(pose['x'],pose['y'])<.01 and pose['yaw']==pytest.approx(-math.pi/2,abs=.15)
        await m.close()
    asyncio.run(run())


def test_sparse_inference_uses_actual_frames_near_model_priorities_only():
    from campus_mission.moving_observation import prioritized_views
    groups = [(n,[{'track_percentage':n}]) for n in range(101) if n not in (70,71)]
    ordered, budget = prioritized_views(groups, {'percentages':[70,20,88],'seconds':90})
    assert [i for i,_ in ordered]==[69,20,88] and budget==90


@pytest.mark.parametrize('vacancy,examined', [(True,2),(False,4)])
def test_track_report_stops_on_evidence_and_attaches_one_real_frame(vacancy,examined):
    from campus_mission.ai import AI
    from campus_mission.conversation import analysis_report
    ai = AI()
    calls = []
    async def classify(question, place, group):
        assert len(group)==1
        name = group[0]['file']
        calls.append(name)
        found = vacancy and len(calls)==2
        return {'basis':'visible_empty_bay' if found else 'only_occupied_visible',
                'summary':'빈 주차면이 보여요.' if found else '보이는 면에 차가 있어요.',
                'input_files':[name],'verdict':'observed','evidence':[],'limitations':[]}
    async def describe(facts,schema,guidance):
        assert facts['empty_bay_observed']==vacancy and facts['examined_views']==examined
        return {'photo':1,'reason':facts['findings'][0]['summary'],
                'conclusion':'확인한 화면에 한 칸이 비어 보여요.' if vacancy else '다른 곳까지 판단하기 어려워요.'}
    ai._analyze_view, ai.map_proposal = classify, describe
    photos = [{'stop_index':i,'file':f'{i}.jpg','stamp':i,'track_frame':True,
               'track_percentage':i*10,'track_review':{'percentages':[20,80,40,60],'seconds':90}} for i in range(11)]
    result = asyncio.run(ai.analyze('주차 가능한 자리가 있는지 확인해줘','누리관 주차장',photos))
    assert len(calls)==examined and (result['verdict']=='observed')==vacancy
    report = analysis_report(result,photos)
    assert [v['files'] for v in report['views']]==[[calls[1] if vacancy else calls[0]]]


def test_straight_drive_via_poses_keep_camera_positions_independent():
    from campus_mission.parking_policy import route_stops
    def stop(x,y,role):
        return {'pose':{'x':x,'y':y,'yaw':0.},'role':role}
    captures=[stop(0.,0.,'observe'),stop(10.,0.,'observe')]
    exit_stop=stop(12.,4.,'exit')
    plan={'stops':[*captures,exit_stop],'capture_track':{'frames':list(captures)}}
    waypoints=route_stops(plan)
    assert [s['pose']['x'] for s in waypoints]==[0.,2.5,5.,7.5,10.,12.]
    assert plan['capture_track']['frames']==captures and plan['stops']==[*captures,exit_stop]
    for i in range(1,len(waypoints)):
        validate_aisle_leg(plan,i,[waypoints[i-1]['pose'],waypoints[i]['pose']],waypoints)


def test_track_review_prefers_a_sharp_frame_only_near_the_requested_viewpoint():
    from campus_mission.moving_observation import prioritized_views
    frames=[(i,[{'track_percentage':i,'clarity':quality}]) for i,quality in
            [(12,100),(20,1),(23,8),(80,4)]]
    selected,_=prioritized_views(frames,{'percentages':[20,80,100],'seconds':90})
    assert [i for i,_ in selected]==[23,80]


def test_parking_survey_from_either_end_recomputes_visible_forward_poses(config):
    import json
    from pathlib import Path
    from PIL import Image
    from campus_mission.semantic import Evidence, Feature, ObservationPlanner
    from campus_mission.moving_observation import visible_samples
    from test_semantic import feature

    Image.new('L',(600,180),254).save(Path(config['map_yaml']).with_name('map.pgm'))
    c=calibrated(catalog(config))
    lot=c.semantic.save(Feature(id='sem_row_lot',name='주차장',kind='parking'))
    with c.semantic.connect() as db:
        for node,x in enumerate((11.,13.),start=1):
            db.execute('INSERT INTO frames(node_id,pose,image_sha256,has_depth) VALUES (?,?,?,1)',
                       (node,json.dumps(dict(x=x,y=1.,yaw=0.)),'a'*64))
    evidence=[Evidence(source='test_camera',method='rgbd_multiview',node_id=node,image_sha256='a'*64) for node in (1,2)]
    for index,x in enumerate((17.,31.)):
        row=feature(fid=f'sem_row_{index}',name=f'주차열 {index}',kind='parking_section',
                    points=[(x,2.)],parent_id=lot.id)
        c.semantic.save(row.model_copy(update={'evidence':evidence}))
    planner=ObservationPlanner(c)
    for origin,sign in [(0.,1),(48.,-1)]:
        plan=planner.plan(lot.id,dict(x=origin,y=0.,yaw=0.),'주차장 빈자리 확인해줘')
        assert plan['travel_style']=='straight_aisle' and plan['sample_coverage']==1
        stops=plan['stops']
        assert all(sign*(b['pose']['x']-a['pose']['x'])>0 for a,b in zip(stops,stops[1:]))
        for stop in stops:
            assert sign*math.cos(stop['pose']['yaw'])>.99
            assert visible_samples(c,plan,stop['pose'],stop['sample_ids'])==set(stop['sample_ids'])


def test_stationary_selection_survives_location_acquisition_without_another_model_call(config):
    from campus_mission.plan_preview import preview_plan,route_preview
    from test_plan_refinement import cafe_catalog

    async def run():
        c=cafe_catalog(config)
        bridge=FakeBridge()
        bridge.state.update(pose=None,map_match=False,ready=False)
        class IdleModel(Model):
            calls=0
            async def choose_inspection_views(self,facts,schema):
                assert not bridge.state.get('map_match')
                self.calls+=1
                return {'selection':[1],'reply':'지도에 표시한 목적지가 맞나요?'}
        ai=IdleModel(1)
        manager=Manager(c,bridge,ai,config['data_dir'])
        request={'task':'inspect','place_id':'sem_cafe_door','question':'카페가 영업 중인지 확인해줘'}
        preview=await preview_plan(manager,request,request['question'],compute_route=False)
        assert preview['plan']['stops']==[] and ai.calls==1
        expected=preview['_resolved_region']['stops']
        bridge.state.update(ready=True,map_match=True,pose=dict(x=0.,y=0.,yaw=0.))
        async def route(c,start,stops):
            assert stops==expected
            return {'status':'planned','legs':[]}
        await route_preview(manager,preview,route_builder=route)
        assert preview['route']['status']=='planned' and ai.calls==1 and not bridge.calls
        await manager.close()
    asyncio.run(run())


def test_reviewed_transit_is_replanned_in_short_legs_without_changing_capture_track():
    from campus_mission.parking_policy import route_stops, retain_transit_poses

    def pose(x):
        return {'x':float(x), 'y':0., 'yaw':0.}
    plan = {'capture_track':{'frames':[pose(80),pose(86)]},
            'stops':[{'pose':pose(80)}, {'pose':pose(86)}, {'pose':pose(130),'role':'exit'}]}
    original = route_stops(plan)
    route = {'status':'planned','legs':[]}
    start = 0
    for stop in original:
        end = int(stop['pose']['x'])
        route['legs'].append({'length_m':end-start,'path':[pose(x) for x in range(start,end+1)]})
        start = end

    retain_transit_poses(plan,route,original)
    stops = route_stops(plan)
    assert [s['pose'] for s in stops] == [leg['path'][-1] for leg in route['legs']]
    assert max(leg['length_m'] for leg in route['legs']) <= 20
    assert plan['capture_track']['frames'] == [pose(80),pose(86)]
    assert [s['pose']['x'] for s in stops if s.get('role')=='approach_via'] == [20,40,60]
    assert len([s for s in stops if s.get('role')=='exit_via'])==2
    for i,leg in enumerate(route['legs']):
        validate_aisle_leg(plan,i,leg['path'],stops)
    first_aisle = next(i for i,s in enumerate(stops) if s['pose']==pose(83))
    with pytest.raises(ValueError):
        validate_aisle_leg(plan,first_aisle,[pose(80),{**pose(81),'y':2},pose(83)],stops)


@pytest.mark.parametrize('extent', ['area','target_point'])
def test_unregistered_survey_uses_requested_ground_as_evidence(config,extent):
    from types import SimpleNamespace
    current=calibrated(catalog(config))
    current.display.update(labels=[{'name':'서관','x':-5,'y':0},{'name':'동관','x':5,'y':0}])
    class SpatialModel(Model):
        async def map_proposal(self,facts,schema,guidance):
            if 'located' in schema['properties']:
                return {'located':True,'extent':'target_point','reference':'서관','toward':'동관','fraction':0.,
                        'along_m':5.,'right_offset_m':0.,'up_offset_m':0.,'radius_m':4.,
                        'image_detail':'overview','name':'서관 앞 보행로','reply':'표시한 곳이 맞나요?'}
            raise AssertionError('Grounded camera poses come from calibrated geometry')
    request = '보행로 여러 곳을 확인해 줘' if extent=='area' else '보행로 바닥의 이 지점을 확인해 줘'
    plan=asyncio.run(described_plan(SimpleNamespace(catalog=current,ai=SpatialModel(0)),{'task':'inspect'},request))
    if extent=='area':
        assert len(plan['stops'])>1 and len(plan['samples'])>len(plan['stops'])
        covered=set().union(*(s['sample_ids'] for s in plan['stops']))
        assert len(covered)/len(plan['samples'])==plan['sample_coverage']
        assert set(plan['unobserved_sample_ids'])==set(range(len(plan['samples'])))-covered
    else:
        assert plan['samples']==[[0.,0.]] and len(plan['stops'])==1
        p=plan['stops'][0]['pose']
        assert 1.5<=math.hypot(p['x'],p['y'])<=8.
        assert abs(math.remainder(p['yaw']-math.atan2(-p['y'],-p['x']),math.tau)) < .15


def test_metric_offset_uses_landmarks_only_as_references(config):
    from types import SimpleNamespace
    from campus_mission.relative_location import description_target, ground_relative_target, DESCRIBED
    current = catalog(config)
    current.display['labels'] = [{'name':n,'x':i,'y':0} for i,n in enumerate(['서관','광장','동관'])]
    places = [description_target(),*(SimpleNamespace(id=n,name=n,aliases=[]) for n in ('서관','광장','동관'))]
    request = '서관에서 광장 쪽으로 5미터 떨어진 지점의 바닥을 확인해 줘'
    d = {'task':'inspect','place_id':'서관'}
    assert ground_relative_target(d,request,places,current)['place_id']==DESCRIBED
    assert ground_relative_target(d,'서관 정문을 확인해 줘',places,current)==d
    destination = {'task':'inspect','place_id':'동관'}
    assert ground_relative_target(destination,request+' 그 다음 동관을 확인해 줘',places,current)==destination


def test_location_without_a_reference_stays_a_clarification(config):
    from types import SimpleNamespace
    from campus_mission.relative_location import MapClarification
    class NoReference(Model):
        async def map_proposal(self,facts,schema,guidance):
            assert 'located' in schema['properties']
            return {'located':False,'reply':'어느 건물 근처인지 알려 주세요.'}
    manager = SimpleNamespace(catalog=calibrated(catalog(config)),ai=NoReference(0))
    with pytest.raises(MapClarification,match='어느 건물'):
        asyncio.run(described_plan(manager,{'task':'inspect'},'저번에 봤던 저쪽을 확인해줘'))


def test_localized_survey_preserves_navigation_and_uses_measured_track(config):
    from types import SimpleNamespace
    ai=SimpleNamespace(provider='ollama',resources=object())  # Has no model API.
    current=calibrated(catalog(config))
    for length in (6.,18.):
        stops=[{'pose':{'x':x,'y':0.,'yaw':0.},'sample_ids':[i]} for i,x in enumerate((0.,length))]
        plan={'capture_track':{'length_m':length},'target_name':'주차열','stops':stops,'samples':[],
              'observation_task':{'objective':'availability','minimum_camera_distance_m':1.5,'max_camera_distance_m':8.}}
        asyncio.run(select_views(ai,current,plan,'빈자리 확인',live_origin=True))
        frames=plan['capture_track']['frames']
        assert frames[0]==stops[0] and frames[-1]==stops[-1]
        assert plan['view_selection']['method']=='map_camera_geometry'
        assert 2<=len(frames)<=12
        if length==6.:
            shorter=len(frames)
        else:
            assert len(frames)>shorter
    plan.pop('capture_track')
    plan['view_options']=list(stops)
    plan['stops']=stops[:1]
    asyncio.run(select_views(ai,current,plan,'지점 확인',live_origin=True))
    assert plan['stops']==stops[:1]
