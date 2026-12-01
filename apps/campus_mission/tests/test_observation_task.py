import math
import json

import pytest
from test_mission import config, catalog, FakeBridge, FakeAI
from test_semantic import calibrated, feature
from campus_mission.semantic import Feature, ObservationPlanner
from campus_mission.observation_task import UnverifiedTarget, compile_task
from legacy_intent_grounding import ground_intent
from campus_mission.manager import Manager


def square(c,fid='sem_hall',name='누리관',x=0):
    return c.semantic.save(feature(fid=fid,name=name,kind='building',geometry_type='Polygon',
                                    points=[(x-1,-1),(x+1,-1),(x+1,1),(x-1,1),(x-1,-1)]))


def north_reference(c):
    with c.semantic.connect() as db:
        db.execute('INSERT OR REPLACE INTO metadata VALUES(?,?)',('geographic_north',json.dumps(
            {'verified':True,'yaw':math.pi/2,'map_fingerprint':c.fingerprint,'source':'synthetic_test_survey'})))


def test_same_target_different_requests_change_observation_scope(config):
    c=calibrated(catalog(config));north_reference(c);f=square(c);p=ObservationPlanner(c)
    north=compile_task(p,f,'누리관 북쪽 외곽 확인')
    south=compile_task(p,f,'누리관 남쪽 외곽 확인')
    around=compile_task(p,f,'누리관 주변 반경 2m 쓰레기 확인')
    assert all(y>0 for x,y in north.samples)
    assert all(y<0 for x,y in south.samples)
    assert set(north.samples)!=set(south.samples)
    assert around.relation=='surroundings' and around.objective=='litter'
    assert all(not(-1<=x<=1 and -1<=y<=1) for x,y in around.samples)


def test_reading_sign_generates_close_poses(config):
    c=calibrated(catalog(config));c.semantic.save(feature(fid='sem_sign',name='안내판',kind='sign'))
    plan=ObservationPlanner(c).plan('sem_sign',question='안내판 문구 읽어줘')
    assert plan['observation_task']['objective']=='read_text'
    assert plan['observation_task']['max_camera_distance_m']==4
    assert all(math.hypot(s['pose']['x'],s['pose']['y'])<4.5 for s in plan['stops'])


def test_seating_group_uses_measured_children_without_claiming_whole_footprint(config):
    c=calibrated(catalog(config));parent=c.semantic.save(Feature(id='sem_seats',name='카페 야외 좌석',kind='bench'))
    for fid,x in [('sem_left',-2),('sem_right',2)]:
        c.semantic.save(feature(fid=fid,name=fid,kind='bench',points=[(x,0)],
                                parent_id=parent.id,geometry_scope='observed_surface'))
    planner=ObservationPlanner(c);t=compile_task(planner,parent,'카페 야외 좌석에 자리 있나 확인')
    assert {f.id for f in t.features}=={'sem_left','sem_right'}
    assert t.coverage_scope=='observed_surface_only' and len(t.samples)==2
    with pytest.raises(ValueError,match='한쪽 면'):
        compile_task(planner,parent,'카페 야외 좌석 전체에 몇 명 있나 확인')


def test_between_is_region_not_one_building_and_is_grounded(config):
    c=calibrated(catalog(config));a=square(c,'sem_a','누리관',-2.5);b=square(c,'sem_b','도서관',2.5)
    text='누리관과 도서관 사이 통로가 막혔는지 확인해줘'
    resolved=c.semantic.resolve(text)
    assert resolved['status']=='resolved'
    task=compile_task(ObservationPlanner(c),a,text)
    assert task.relation=='between' and len(task.features)==2
    assert all(-1.5<=x<=1.5 for x,y in task.samples)
    proposal={'task':'inspect','place_id':a.id,'category':'','nearest':False,'question':'','reply':'확인합니다.'}
    result=ground_intent(proposal,text,c.semantic.targets(),[])
    assert result['task']=='inspect' and result['question']==text
    plan=ObservationPlanner(c).plan(a.id,question=text)
    assert len(plan['stops'])>=2 and len(plan['observation_task']['references'])==2


def test_parking_named_by_neighboring_buildings_keeps_requested_scope(config):
    c=calibrated(catalog(config))
    lot=c.semantic.save(Feature(id='sem_main_lot',name='본부·웅비관 주차장',kind='parking'))
    row=c.semantic.save(feature(fid='sem_main_row',name='관측된 주차열',kind='parking_section',parent_id=lot.id))
    door=c.semantic.save(Feature(id='sem_main_gate',name=lot.name+' 입구',kind='entrance',parent_id=lot.id))
    c.semantic.save(Feature(id='sem_wungbi',name='웅비관',kind='building'))
    c.semantic.save(Feature(id='sem_main',name='본부',kind='building'))
    planner=ObservationPlanner(c)
    for request in ('자리가 있는지 본부랑 웅비관 사이에 있는 주차장 한번 둘러봐줘',
                    '본부와 웅비관 사이 주차장의 빈자리 확인', '웅비관 정문 쪽에 있는 주차장에 자리 있나 봐줘'):
        task=compile_task(planner,lot,request)
        assert [f.id for f in task.features]==[row.id]
        assert task.relation=='parking_sections' and task.objective=='availability'
        assert task.question==request
    with pytest.raises(UnverifiedTarget) as error:
        compile_task(planner,lot,'본부랑 웅비관 사이에 있는 주차장 입구 막힘 확인')
    assert error.value.target_id==door.id
    with pytest.raises(ValueError,match='기준'):
        compile_task(planner,lot,'왼쪽만 봐줘, 본부랑 웅비관 사이에 있는 주차장')
    with pytest.raises(ValueError,match='두 장소'):
        compile_task(planner,lot,'다른 건물과 웅비관 사이에 있는 주차장 빈자리 확인')


def test_between_long_buildings_covers_full_shared_corridor(config):
    c=catalog(config)
    objects=[]
    for fid,name,x in [('sem_a','누리관',-2.5),('sem_b','도서관',2.5)]:
        objects.append(c.semantic.save(feature(fid=fid,name=name,kind='building',geometry_type='Polygon',
            points=[(x-.5,-3),(x+.5,-3),(x+.5,3),(x-.5,3),(x-.5,-3)])))
    task=compile_task(ObservationPlanner(c),objects[0],'누리관과 도서관 사이 통로 확인')
    assert min(y for x,y in task.samples)<-2 and max(y for x,y in task.samples)>2


def test_new_facility_subtype_and_multiple_objects(config):
    c=calibrated(catalog(config));parent=square(c)
    for i,x in enumerate((-2,2)):
        c.semantic.save(feature(fid=f'sem_vendor_{i}',name=f'누리관 자판기 {i}',kind='vending_machine',points=[(x,0)],parent_id=parent.id))
    p=ObservationPlanner(c)
    with pytest.raises(ValueError,match='여러 개'):compile_task(p,parent,'누리관 자판기 확인')
    task=compile_task(p,parent,'누리관 주변 자판기 모두 확인')
    assert task.relation=='objects' and len(task.features)==2
    assert set(task.samples)=={(-2.,0.),(2.,0.)}


@pytest.mark.parametrize('text,reason',[
    ('누리관 뒤쪽 확인','기준'),('누리관 주변 반경 100m 확인','반경'),
    ('누리관 그늘에 빈자리 확인','조건'),('누리관과 미지의건물 사이 확인','두 장소'),
    ('누리관에서 10m 떨어져서 촬영','거리 지정'),('누리관 주변 자전거거치대 확인','위치 근거'),
])
def test_unsupported_or_ungrounded_request_does_not_drop_qualifier(config,text,reason):
    c=catalog(config);f=square(c)
    with pytest.raises(ValueError,match=reason):compile_task(ObservationPlanner(c),f,text)


def test_manager_passes_question_and_blocks_draft_before_hardware(config):
    c=calibrated(catalog(config));north_reference(c);f=square(c);b=FakeBridge();m=Manager(c,b,FakeAI(),config['data_dir'])
    plan=m.observation_plan({'task':'inspect','place_id':f.id,'question':'누리관 북쪽 외곽 확인'})
    assert all(y>0 for x,y in plan['samples'])
    c.semantic.save(Feature(id='sem_draft',name='도서관',kind='building'))
    with pytest.raises(ValueError,match='검증'):
        m.observation_plan({'task':'inspect','place_id':f.id,'question':'누리관과 도서관 사이 확인'})
    assert b.calls==[]


def test_cardinal_direction_never_assumes_map_y_is_north(config):
    c=catalog(config);f=square(c)
    with pytest.raises(ValueError,match='동서남북 정합'):compile_task(ObservationPlanner(c),f,'누리관 북쪽 확인')


def test_literal_spatial_words_in_facility_name_are_not_new_relations(config):
    c=calibrated(catalog(config));f=c.semantic.save(feature(name='캐노피 사이 진입부',aliases=['자전거 보관소 입구']))
    for name in (f.name,*f.aliases):
        assert c.semantic.resolve(name+' 막혔는지 확인')['target_id']==f.id
        task=compile_task(ObservationPlanner(c),f,name+' 막혔는지 확인')
        assert task.relation=='target' and task.features[0].id==f.id


def test_observation_prefers_semantic_geometry_over_duplicate_legacy_name(config):
    from types import SimpleNamespace
    c=catalog(config);f=c.semantic.save(Feature(id='sem_legacy_name',name='중앙광장',kind='landmark'))
    old=SimpleNamespace(id='old_square',name='중앙광장',aliases=[],category='landmark')
    proposal={'task':'inspect','place_id':old.id,'category':'','nearest':False,'question':'','reply':'확인합니다.'}
    result=ground_intent(proposal,'중앙광장 주변 확인',[old,*c.semantic.targets()],[])
    assert result['place_id']==f.id


def test_generic_facility_can_only_bind_when_unique(config):
    c=catalog(config);f=c.semantic.save(Feature(id='sem_vendor',name='녹색 차양 음료 판매기',kind='vending_machine'))
    proposal={'task':'inspect','place_id':f.id,'category':'','nearest':False,'question':'','reply':'확인합니다.'}
    assert ground_intent(proposal,'자판기 품절인지 확인',c.semantic.targets(),[])['task']=='inspect'
    c.semantic.save(Feature(id='sem_vendor2',name='다른 음료 판매기',kind='vending_machine'))
    assert ground_intent(proposal,'자판기 품절인지 확인',c.semantic.targets(),[])['task']=='clarify'


def test_legacy_physical_sign_grounding_remains_in_archived_fixtures(config):
    c=catalog(config);c.semantic.save(Feature(id='sem_sign',name='광장 안내판',kind='sign'))
    data={'task':'search','place_id':'','category':'','nearest':False,'question':'광장 안내판 문구','reply':'웹에서 확인합니다.'}
    result=ground_intent(data,'광장 안내판 문구 읽어줘',c.semantic.targets(),[])
    assert result['task']=='inspect' and result['place_id']=='sem_sign'
    explicit_web=ground_intent(data,'웹에서 광장 안내판 문구 검색해서 읽어줘',c.semantic.targets(),[])
    assert explicit_web['task']=='search'
