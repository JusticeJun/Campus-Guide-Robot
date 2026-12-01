import asyncio
import json
import math
import uuid

import numpy as np
import pytest
from pydantic import ValidationError
from test_mission import config, catalog, FakeBridge, FakeAI
from campus_mission.catalog import Catalog
from campus_mission.semantic import Feature, Geometry, Evidence, ObservationPlanner
from campus_mission.manager import Manager
from legacy_intent_grounding import ground_intent
from campus_mission.metric_grounding import fuse_landmarks


def calibrated(c):
    camera={'width':1280,'height':720,'fx':907.,'fy':907.,'cx':640.,'cy':360.,
            'camera_to_base':[[0,0,1,.32],[-1,0,0,.03],[0,-1,0,.29]]}
    with c.semantic.connect() as db:
        db.execute('INSERT INTO metadata VALUES (?,?)',('camera_model',json.dumps(camera)))
    return c


def feature(fid='sem_door',name='누리관 광장 출입구',kind='entrance',points=None,geometry_type='Point',**kw):
    return Feature(id=fid,name=name,kind=kind,geometry=Geometry(type=geometry_type,points=points or [(0,0)]),
                   evidence=[Evidence(source='synthetic_test_survey',method='survey')],
                   status='verified',uncertainty_m=.1,**kw)


def test_geometry_rejects_bowtie_duplicates_nonfinite():
    for points in [[(0,0),(2,2),(0,2),(2,0),(0,0)],[(0,0),(1,0),(1,0),(0,0)],[(0,0),(1,float('nan')),(1,2),(0,0)]]:
        with pytest.raises(ValueError):Geometry(type='Polygon',points=points)


def test_revision_and_overlap_protect_boundaries(config):
    c=catalog(config);s=c.semantic
    a=s.save(feature(kind='building',geometry_type='Polygon',points=[(-1,-1),(1,-1),(1,1),(-1,1),(-1,-1)]))
    with pytest.raises(ValueError,match='버전'):s.save(a.model_copy(update={'revision':0}))
    with pytest.raises(ValueError,match='겹칩니다'):s.save(feature(fid='sem_other',kind='parking',geometry_type='Polygon',points=[(0,0),(2,0),(2,2),(0,2),(0,0)]))
    assert len(s.features())==1


def test_display_evidence_cannot_be_verified():
    with pytest.raises(ValueError,match='근거'):
        Feature(id='sem_fake',name='door',kind='entrance',geometry=Geometry(type='Point',points=[(0,0)]),status='verified',uncertainty_m=.01,
                evidence=[Evidence(source='display.yaml',method='display_prior')])


def test_official_place_description_is_not_metric_evidence():
    with pytest.raises(ValueError,match='근거'):
        Feature(id='sem_official',name='공식 흡연부스',kind='smoking_area',
                geometry=Geometry(type='Point',points=[(0,0)]),status='verified',uncertainty_m=.1,
                evidence=[Evidence(source='https://example.edu/notice',method='official_document')])


def test_observed_surface_stays_on_supported_side_and_does_not_imply_whole_boundary(config):
    c=calibrated(catalog(config));evidence=[]
    with c.semantic.connect() as db:
        for n,x in [(1,-.5),(2,.5)]:
            db.execute('INSERT INTO frames(node_id,pose,image_sha256,has_depth) VALUES(?,?,?,1)',
                       (n,json.dumps({'x':x,'y':3.,'yaw':-math.pi/2}),'a'*64))
            evidence.append(Evidence(source='synthetic RGB-D',method='rgbd_multiview',node_id=n,image_sha256='a'*64))
    f=feature(fid='sem_surface',name='좌석 전면',kind='bench',geometry_scope='observed_surface').model_copy(update={'evidence':evidence})
    c.semantic.save(f);planner=ObservationPlanner(c);p=planner.plan(f.id,question='좌석 전면에 사람이 있나 확인')
    assert p['observation_task']['coverage_scope']=='observed_surface_only'
    assert all(s['pose']['y']>abs(s['pose']['x'])-.1 for s in p['stops'])
    with pytest.raises(ValueError,match='한쪽 면'):
        planner.plan(f.id,question='좌석 전면 전체를 확인해줘')


def test_surface_patch_fusion_rejects_disagreement_and_duplicate_support():
    from campus_mission.metric_grounding import fuse_surface_patch
    patch=np.array([[x,0,z] for x in np.arange(0,.21,.05) for z in (0,.05,.1)])
    result=fuse_surface_patch([patch,patch+[.01,.02,0],patch+[-.01,.01,0]],[[0,3],[1,3],[2,3]])
    assert result['geometry_scope']=='observed_surface' and result['max_view_disagreement_m']<.03
    assert 'points' not in result and 'point' in result
    for clouds in ([patch,patch,patch+[0,1,0]],[np.zeros((20,3))]*3):
        with pytest.raises(ValueError,match='common measured'):
            fuse_surface_patch(clouds,[[0,3],[1,3],[2,3]])


def test_historical_surface_visibility_is_confined_to_measured_observer(config, monkeypatch):
    c=calibrated(catalog(config));evidence=[]
    with c.semantic.connect() as db:
        for n,x in [(1,-.5),(2,.5)]:
            db.execute('INSERT INTO frames(node_id,pose,image_sha256,has_depth) VALUES(?,?,?,1)',
                       (n,json.dumps({'x':x,'y':3.,'yaw':math.atan2(-3.,-x)}),'a'*64))
            evidence.append(Evidence(source='synthetic RGB-D',method='rgbd_multiview',node_id=n,image_sha256='a'*64))
    f=feature(fid='sem_surface',name='좌석 전면',kind='bench',geometry_scope='observed_surface').model_copy(update={'evidence':evidence})
    c.semantic.save(f);planner=ObservationPlanner(c)
    monkeypatch.setattr(planner,'visible',lambda *args:False)
    original_free=planner.free
    # Force the compensated candidate, not the pre-existing same-base fallback.
    monkeypatch.setattr(planner,'free',lambda x,y:original_free(x,y) and
                        min(math.dist((x,y),p) for p in [(-.5,3.),(.5,3.)])>.001)
    p=planner.plan(f.id,question='좌석 전면 확인')
    for stop in p['stops']:
        pose=stop['pose'];a=pose['yaw']
        optical=(pose['x']+.32*math.cos(a)-.03*math.sin(a),pose['y']+.32*math.sin(a)+.03*math.cos(a))
        source_origins=[]
        for x in [-.5,.5]:
            a=math.atan2(-3.,-x)
            source_origins.append((x+.32*math.cos(a)-.03*math.sin(a),3.+.32*math.sin(a)+.03*math.cos(a)))
        assert min(math.dist(optical,o) for o in source_origins)<=.001
        assert stop['view_quality']['historical_visibility_nodes']
    # A regular landmark has no measured-surface exception, even at the same XY.
    c.semantic.save(feature(fid='sem_regular',kind='bench'))
    with pytest.raises(ValueError):planner.plan('sem_regular')
    # Historical visibility never overrides the rover footprint clearance.
    monkeypatch.setattr(planner,'free',lambda *args:False)
    with pytest.raises(ValueError):planner.plan(f.id)


def test_surface_patch_rejects_two_disconnected_supported_patches():
    from campus_mission.metric_grounding import fuse_surface_patch
    patch=np.array([[x,0,z] for x in np.arange(0,.21,.05) for z in (0,.05,.1)])
    split=np.concatenate([patch,patch+[1,0,0]])
    with pytest.raises(ValueError,match='ambiguous'):
        fuse_surface_patch([split]*3,[[0,3],[1,3],[2,3]])


def test_holdout_outside_image_is_unobservable_not_failed_geometry():
    from campus_mission.metric_grounding import validate_surface_holdout
    depth=np.full((80,100),2000,dtype=np.uint16);intr=np.array([100.,100.,50.,40.])
    transform=np.column_stack((np.eye(3),np.zeros(3)))
    mask=np.ones(depth.shape,bool)
    outside=validate_surface_holdout([-2,0,2],depth,intr,transform,transform,mask)
    assert outside['status']=='unobservable' and outside['reason']=='outside_image'
    assert validate_surface_holdout([0,0,2],depth,intr,transform,transform,mask)['status']=='supported'
    # In-frame but genuinely inconsistent depth is not hidden as missing data.
    assert validate_surface_holdout([0,0,3],depth,intr,transform,transform,mask)['status']=='unsupported'


def test_frame_identity_required(config):
    c=catalog(config)
    f=feature().model_copy(update={'evidence':[Evidence(source='test',method='rgbd_multiview',node_id=n,image_sha256='a'*64) for n in [1,2]]})
    with pytest.raises(ValueError,match='프레임'):c.semantic.save(f)


def test_map_revision_cannot_reuse_semantics(config,tmp_path):
    c=Catalog(config['map_yaml'],config['places_file'])
    c.semantic.save(feature())
    from PIL import Image
    im=Image.open(tmp_path/'map.pgm');im.putpixel((50,50),0);im.save(tmp_path/'map.pgm')
    with pytest.raises(ValueError,match='시맨틱'):Catalog(config['map_yaml'],config['places_file'])


def test_draft_or_uncalibrated_target_never_plans(config):
    c=catalog(config)
    c.semantic.save(Feature(id='sem_candidate',name='문',kind='entrance'))
    with pytest.raises(ValueError,match='검증'):ObservationPlanner(c).plan('sem_candidate')
    c.semantic.save(feature())
    with pytest.raises(ValueError,match='카메라'):ObservationPlanner(c).plan('sem_door')


def test_calibrated_point_pose_and_footprint(config):
    c=calibrated(catalog(config));c.semantic.save(feature())
    planner=ObservationPlanner(c);p=planner.plan('sem_door')
    assert p['sample_coverage']==1 and len(p['stops'])==1 and not p['route_validated']
    goal=p['stops'][0]['pose'];assert planner.free(goal['x'],goal['y'])
    assert abs(math.atan2(math.sin(goal['yaw']-math.atan2(-goal['y'],-goal['x'])),math.cos(goal['yaw']-math.atan2(-goal['y'],-goal['x']))))<.05
    assert not planner.free(4.8,4.8)


def test_unknown_and_wall_occlude(config):
    c=calibrated(catalog(config));planner=ObservationPlanner(c)
    c.occupancy[:,50]=-1
    assert not planner.visible((-2,0),(2,0))
    c.occupancy[:,50]=100
    assert not planner.visible((-2,0),(2,0))


def test_parking_area_requires_separate_views(config):
    c=calibrated(catalog(config))
    c.semantic.save(feature(fid='sem_parking',name='주차장',kind='parking',geometry_type='Polygon',points=[(-1,-1),(1,-1),(1,1),(-1,1),(-1,-1)]))
    plan=ObservationPlanner(c).plan('sem_parking')
    assert len(plan['stops'])>=2
    seen=set().union(*(set(s['sample_ids']) for s in plan['stops']))
    assert seen==set(range(len(plan['samples'])))


def test_subobjects_and_left_right_ambiguity(config):
    c=catalog(config);s=c.semantic
    s.save(Feature(id='sem_cafe',name='파라다이스카페',kind='cafe'))
    s.save(Feature(id='sem_cafe_door',name='파라다이스카페 출입문',kind='entrance',parent_id='sem_cafe'))
    s.save(Feature(id='sem_cafe_bench',name='파라다이스카페 앞 벤치',kind='bench',parent_id='sem_cafe'))
    assert s.resolve('파라다이스 카페 영업중이냐')['target_id']=='sem_cafe_door'
    assert s.resolve('파라다이스카페 앞 벤치 자리 있어?')['target_id']=='sem_cafe_bench'
    assert s.resolve('파라다이스카페 좌측문 확인')['status']=='clarify'
    proposed={'task':'inspect','place_id':'sem_cafe_door','category':'','nearest':False,'question':'','reply':'확인합니다.'}
    assert ground_intent(proposed,'파라다이스카페 영업중이냐',s.targets(),[])['task']=='inspect'


def test_new_semantic_request_has_no_hardware_effect_if_draft(config):
    async def run():
        c=catalog(config);c.semantic.save(Feature(id='sem_draft',name='문',kind='entrance'))
        b=FakeBridge();m=Manager(c,b,FakeAI(),config['data_dir'])
        with pytest.raises(ValueError,match='검증'):
            await m.start({'request_key':uuid.uuid4().hex,'place_id':'sem_draft','task':'inspect','question':'문 확인'})
        assert not b.calls
        await m.close()
    asyncio.run(run())


def test_multi_stop_capture_keeps_every_view_and_goal(config):
    async def run():
        c=calibrated(catalog(config));c.semantic.save(feature())
        b=FakeBridge();m=Manager(c,b,FakeAI(),config['data_dir'])
        m.observation_plan=lambda request:{'target_id':'sem_door','target_name':'문','frame_id':'map','map_fingerprint':c.fingerprint,
            'stops':[{'pose':{'x':1,'y':1,'yaw':0},'sample_ids':[0]}, {'pose':{'x':2,'y':1,'yaw':0},'sample_ids':[1]}]}
        await m.start({'request_key':uuid.uuid4().hex,'place_id':'sem_door','task':'inspect','question':'문 확인'})
        await m.runner
        mission=m.history()[0]
        assert mission['state']=='succeeded'
        goals=[kw['goal_id'] for op,kw in b.calls if op=='navigate']
        assert len(set(goals))==2
        assert len(mission['photos'])==4
        assert [p['stop_index'] for p in mission['photos']]==[0,0,1,1]
        assert len({p['file'] for p in mission['photos']})==4
        await m.close()
    asyncio.run(run())


def test_multiview_rejects_conflicting_measurements():
    with pytest.raises(ValueError,match='disagreement'):
        fuse_landmarks([{'points':[[0,0,0]]},{'points':[[1,0,0]]}],[[0,0],[2,0]])
    with pytest.raises(ValueError,match='baseline'):
        fuse_landmarks([{'points':[[0,0,0]]},{'points':[[0,0,0]]}],[[0,0],[.1,0]])


def test_explicit_confirmation_retains_target_and_original_question(config):
    c=catalog(config);c.semantic.save(feature())
    proposed={'task':'inspect','place_id':'sem_door','category':'','nearest':False,'question':'','reply':'확인합니다.'}
    history=[{'role':'user','content':'누리관 좌측문 막혀있어?'},
             {'role':'assistant','content':'누리관 광장 출입구를 말씀하시나요?'}]
    decision=ground_intent(proposed,'네',c.semantic.targets(),history)
    assert decision['task']=='inspect' and decision['place_id']=='sem_door'
    assert '막혀' in decision['question'] and '좌측' not in decision['question']


def test_terminal_wall_is_only_visible_with_bounded_surface_uncertainty(config):
    c=calibrated(catalog(config));p=ObservationPlanner(c)
    # A wall directly at the measured object is visible; it is not a free target.
    c.occupancy[:,69:71]=100
    assert not p.visible((0,0),(2,0))
    assert p.visible((0,0),(2,0),.2)
    c.occupancy[:,60]=100
    assert not p.visible((0,0),(2,0),.2)
    c.occupancy[:,60]=0;c.occupancy[:,69:71]=-1
    assert not p.visible((0,0),(2,0),.2)


def test_semantic_preview_api_is_read_only_and_authenticated(config):
    from fastapi.testclient import TestClient
    from campus_mission.app import create_app
    c=calibrated(catalog(config));c.semantic.save(feature())
    bridge=FakeBridge();app=create_app(config,bridge=bridge,ai=FakeAI())
    with TestClient(app) as client:
        assert client.get('/api/semantic').status_code==401
        headers={'Authorization':'Bearer test-secret'}
        response=client.post('/api/semantic/plan',headers=headers,json={'target_id':'sem_door'})
        assert response.status_code==200 and response.json()['status']=='planned'
        assert bridge.calls==[]
        assert client.get('/api/state',headers=headers).json()['active'] is None


def test_multistop_analysis_does_not_drop_earlier_views(monkeypatch):
    from campus_mission.ai import AI
    async def run():
        ai=AI();ai.provider='ollama';seen=[]
        async def respond(payload):
            images=[p for p in payload['input'][0]['content'] if p['type']=='input_image']
            seen.extend(p['image_url'] for p in images)
            return {'output':[{'type':'message','content':[{'type':'output_text','text':json.dumps({'verdict':'observed','summary':'좌석 일부가 보입니다.','evidence':['좌석'],'limitations':[]})}]}]}
        ai.request=respond
        photos=[{'jpeg':f'view{v}frame{i}','stamp':v*10+i,'pose':{'x':v,'y':0,'yaw':0},'stop_index':v} for v in range(2) for i in range(2)]
        result=await ai.analyze('좌석 빈자리','벤치',photos)
        assert len(seen)==2 and seen[0].endswith('view0frame1') and seen[1].endswith('view1frame1')
        assert len(result['views'])==2 and result['verdict']=='uncertain'
    asyncio.run(run())


def test_measured_entrance_is_observed_from_evidenced_approach_side(config):
    c=calibrated(catalog(config));evidence=[]
    with c.semantic.connect() as db:
        for n,y in [(1,-3),(2,-4)]:
            db.execute('INSERT INTO frames(node_id,pose,image_sha256,has_depth) VALUES(?,?,?,1)',
                       (n,json.dumps({'x':0,'y':y,'yaw':math.pi/2}),'a'*64))
            evidence.append(Evidence(source='test_rgbd',node_id=n,image_sha256='a'*64,method='rgbd_multiview'))
    f=feature(points=[(-1,0),(1,0)],geometry_type='LineString').model_copy(update={'evidence':evidence})
    c.semantic.save(f)
    plan=ObservationPlanner(c).plan(f.id,question='누리관 광장 출입구가 막혔는지 확인')
    assert all(s['pose']['y']<-.5 for s in plan['stops'])


def test_multiple_views_use_distinct_positions_not_in_place_turns(config):
    c=calibrated(catalog(config))
    f=c.semantic.save(feature(kind='boundary',geometry_type='LineString',points=[(-3,0),(3,0)]))
    plan=ObservationPlanner(c).plan(f.id)
    assert len(plan['stops'])>=2
    positions=[(s['pose']['x'],s['pose']['y']) for s in plan['stops']]
    assert all(math.dist(a,b)>=1 for i,a in enumerate(positions) for b in positions[i+1:])


def test_semantic_drive_only_uses_verified_entrance_without_camera_or_vlm(config):
    async def scenario():
        c=calibrated(catalog(config))
        c.semantic.save(Feature(id='sem_cafe',name='파라다이스카페',kind='cafe'))
        c.semantic.save(feature(fid='sem_cafe_entry',name='카페 입구',parent_id='sem_cafe'))
        class NoVision(FakeAI):
            async def analyze(self,*args):pytest.fail('Drive-only must not invoke VLM')
        b=FakeBridge();m=Manager(c,b,NoVision(),config['data_dir'])
        plan=m.observation_plan({'task':'navigate','place_id':'sem_cafe','question':'파라다이스카페로 가줘'})
        assert plan['target_id']=='sem_cafe_entry' and len(plan['stops'])==1
        assert plan['observation_task']['objective']=='approach_only'
        await m.start({'request_key':'semantic-drive','task':'navigate','place_id':'sem_cafe','question':'파라다이스카페로 가줘'})
        await m.runner
        assert m.history()[0]['state']=='succeeded'
        assert not any(op=='capture' for op,_ in b.calls)
        await m.close()
    asyncio.run(scenario())


def test_frontal_view_prefers_corridor_interior_and_centers_door(config):
    c=calibrated(catalog(config))
    # A straight corridor with a measured doorway at its end. The start is
    # deliberately near the right wall; arrival must not inherit that bias.
    for row in range(c.height):
        for col in range(c.width):
            x=c.origin[0]+(col+.5)*c.resolution
            y=c.origin[1]+(c.height-row-.5)*c.resolution
            c.occupancy[row,col]=0 if -2.2<x<2.2 and -4<y<3.5 else 100
    c.semantic.save(feature(fid='sem_door',name='문',points=[(-1,3.4),(1,3.4)],geometry_type='LineString'))
    plan=ObservationPlanner(c).plan('sem_door',{'x':1.3,'y':-2,'yaw':1.57})
    stop=plan['stops'][0];q=stop['view_quality']
    assert abs(stop['pose']['x'])<.6 and q['clearance_m']>1.5
    assert q['image_center_error_deg']<1 and q['surface_view_angle_deg']<5


@pytest.mark.parametrize('task',['photograph','inspect'])
def test_operator_main_gate_note_does_not_redirect_observation_to_plaza_door(config,task):
    from campus_mission.manager import Manager
    from campus_mission.plan_preview import preview_plan
    from test_mission import FakeBridge,FakeAI
    async def run():
        c=catalog(config);c.places['nuri'].note='정문'
        c.semantic.save(Feature(id='sem_nuri',name='누리관',kind='building'))
        c.semantic.save(Feature(id='sem_plaza',name='누리관 광장 출입구',kind='entrance',parent_id='sem_nuri'))
        m=Manager(c,FakeBridge(),FakeAI(),config['data_dir'])
        try:
            decision=dict(task=task,place_id='nuri',question='누리관 정문 확인해줘')
            p=await preview_plan(m,decision,decision['question'])
            assert p['plan']['source']=='registered_place'
            assert p['plan']['stops'][0]['pose']==c.places['nuri'].observation_pose.model_dump()
            with pytest.raises(ValueError,match='관찰 범위'):
                m.observation_plan({**decision,'question':'누리관 정문 주변을 둘러봐'})
            assert not m.history() and not any(op=='navigate' for op,_ in m.bridge.calls)
        finally:await m.close()
    asyncio.run(run())
