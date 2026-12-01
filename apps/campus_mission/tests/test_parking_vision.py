import asyncio
import json

import pytest
from campus_mission.ai import AI
from campus_mission.visual_observation import report_subject


@pytest.mark.parametrize('question,place,expected', [
    ('빈자리가 없나요?', '누리관 앞 주차장', 'parking'),
    ('주차열 옆으로 달리면서 촬영했는데 빈자리 있나요?', '대학본부', 'parking'),
    ('사진에서 이 주차장에 주차할 수 있는 빈 주차면이 보이나요?', '대학본부', 'parking'),
    ('빈자리 말고 통로가 막혔는지 확인해줘', '누리관 주차장', None),
    ('빈자리가 있나요?', '벤치', None),
    ('벤치에 앉을 자리가 있나요?', '주차장 옆 벤치', None),
    ('빈자리 있나요?', '주차장 옆 벤치', None),
    ('벤치 말고 주차열 빈자리 알려줘', '누리관', 'parking'),
    ('남는 자리 있어?', '자전거 주차장', None),
    ('장애인 주차면에 빈자리가 있어?', '누리관 주차장', None),
    ('주차장에 빈자리가 있나요? 통로도 막혔는지 봐줘.', '누리관 주차장', None),
    ('표지의 문구를 읽어줘. 보이지 않는 구간까지 빈자리가 있다고 판단하지 마세요.', '주차장', None),
    ('주차장에 주차된 차량은 몇 대야?', '주차장', None),
    ('사진을 찍은 시점에 영업 중이었나요?', '파라다이스카페', 'cafe'),
    ('불과 좌석 쪽 사람을 보고 영업 중인지 확인해 줘.', '파라다이스카페', 'cafe'),
    ('영업 중인지랑 빈 좌석이 있는지도 알려줘.', '파라다이스카페', None),
    ('표지판의 영업시간을 읽어줘.', '파라다이스카페', None),
    ('영업 중이라는 팻말이 붙어 있나요?', '카페', None),
    ('카페 영업 중인가요? 메뉴판도 읽어줘요.', '파라다이스카페', None),
])
def test_specific_visual_question(question, place, expected):
    assert report_subject(question, place) == expected


def analyze(reports, question='주차열에 빈자리가 없나요?', place='누리관 주차장', provider='ollama', frontage=None, model=None):
    ai = AI()
    ai.provider = provider
    if model:
        ai.vlm = model
    calls = []
    async def reply(payload):
        index = len(calls)
        calls.append(payload)
        return {'output': [{'type': 'message', 'content': [
            {'type': 'output_text', 'text': json.dumps(reports[index], ensure_ascii=False)}]}]}
    ai.request = reply
    photos = [{'stop_index':i,'pose':{'x':i,'y':0,'yaw':.4},'stamp':float(i),'jpeg':f'photo{i}'}
              for i in range(len(reports))]
    for photo in photos:
        if frontage is not None:
            photo['cafe_frontage'] = frontage
    return asyncio.run(ai.analyze(question, place, photos)), calls


def test_parking_uses_generic_inference_and_qualifies_only_inconclusive_results():
    positive = {'verdict':'observed','summary':'주차열에 빈자리가 보여요.',
                'evidence':['주차된 두 차량 사이에 표시된 빈 면이 보여요.'],'limitations':[]}
    ambiguous = {'verdict':'uncertain','summary':'주차장이 만차예요.',
                 'evidence':['전체 주차면에 빈자리가 없어요.'],'limitations':[]}
    result, calls = analyze([positive,ambiguous])
    _, generic_calls = analyze([positive], question='경치를 설명해 줘.', place='캠퍼스')
    assert calls[0]['instructions'] == generic_calls[0]['instructions']
    assert calls[0]['text'] == generic_calls[0]['text']
    assert result['views'][0]['result'] == positive
    unclear = result['views'][1]['result']
    assert unclear['verdict'] == 'uncertain' and '어려워요' in unclear['summary']
    assert '만차' not in str(unclear) and '전체 주차면' not in str(unclear)
    assert unclear['limitations']
    assert len(result['views']) == 2


def test_cloud_and_nonparking_views_keep_existing_format_and_summary():
    report = {'verdict':'observed','summary':'좌석이 보여요.','evidence':['좌석'],'limitations':[]}
    for provider, question, place in [('cloud','주차열에 빈자리가 있나요?','주차장'),
                                      ('ollama','앞에 장애물이 있나요?','주차장')]:
        result, calls = analyze([report,report], question, place, provider)
        assert result['verdict'] == 'uncertain'
        assert '좌석이 보여요.' in result['summary']
        assert 'basis' not in calls[0]['text']['format']['schema']['properties']


@pytest.mark.parametrize('view,lighting,activity,setup,basis,expected_cue', [
    ('interior_details_visible','interior_lit','seated_patrons','arranged_seating','likely_open','앉아'),
    ('interior_details_visible','interior_lit','no_visible_person','active_counter_display','likely_open','화면'),
    ('interior_details_visible','interior_lit','unclear','arranged_seating','likely_open','의자'),
    ('interior_details_visible','interior_lit','unclear','unclear','unclear','조명'),
    ('interior_details_visible','interior_dark','unclear','stacked_furniture','likely_closed','가구'),
    ('shuttered_entrance','interior_lit','unclear','arranged_seating','likely_closed','셔터'),
    ('distant_or_obscured','interior_lit','seated_patrons','arranged_seating','unclear','조명'),
    ('distant_or_obscured','not_visible','unclear','unclear','unclear',None),
    ('interior_details_visible','not_visible','seated_patrons','active_counter_display','unclear',None),
    ('interior_details_visible','interior_lit','customer_being_served','unclear','serving_customer','응대'),
])
def test_cafe_reports_observed_cues_and_qualifies_business_status(view, lighting, activity, setup, basis, expected_cue):
    result, calls = analyze([dict(view=view,lighting=lighting,activity=activity,setup=setup)],
                            '사진을 찍은 시점에 카페가 영업 중이었나요?', '파라다이스카페', frontage={'within_view':True})
    assert result['basis'] == basis
    assert result['verdict'] == ('uncertain' if basis == 'unclear' else 'observed')
    if expected_cue:
        assert any(expected_cue in statement for statement in result['evidence'])
    else:
        assert result['evidence'] == []
    if basis.startswith('likely_'):
        assert '보여요' in result['summary'] and result['limitations']
    if view == 'distant_or_obscured':
        assert '앉아' not in ''.join(result['evidence'])
    if view == 'shuttered_entrance':
        assert len(result['evidence']) == 1
    assert calls[0]['text']['format']['schema']['required'] == ['view', 'lighting', 'activity', 'setup']


def test_invalid_model_cue_is_rejected():
    with pytest.raises(ValueError,match='관찰 항목'):
        analyze([dict(view='made_up',lighting='interior_lit',activity='unclear',setup='unclear')],
                '영업 중이었나요?', '카페')

def test_far_and_unregistered_frontages_cannot_promote_lamps_plus_furniture(monkeypatch):
    monkeypatch.delenv('CAMPUS_CAFE_VLM_MODEL', raising=False)
    sample = dict(view='interior_details_visible', lighting='interior_lit', activity='no_visible_person',
                  setup='arranged_seating')
    for frontage in (None, {'within_view':False}, {'within_view':True}):
        result, calls = analyze([sample], '영업 중인가요?', '카페', frontage=frontage)
        expected = 'likely_open' if frontage and frontage['within_view'] else 'unclear'
        assert result['basis'] == expected
        assert calls[0]['_preferred_vision_model']=='qwen3.5:2b-q4_K_M' and calls[0]['_overview_vision']
        if frontage and not frontage['within_view']:
            assert '의자' not in ''.join(result['evidence'])
        _, custom = analyze([sample], '영업 중인가요?', '카페', frontage=frontage, model='custom-vision')
        assert '_preferred_vision_model' not in custom[0]
    for activity in ('seated_patrons','customer_being_served'):
        result, _ = analyze([{**sample,'activity':activity}], '영업 중인가요?', '카페')
        assert result['verdict'] == 'observed'


def test_metric_frontage_requires_approved_survey_calibration_and_capture_pose():
    import contextlib
    import math
    import sqlite3
    from types import SimpleNamespace
    from campus_mission.visual_observation import measure_cafe_frontage

    with contextlib.closing(sqlite3.connect(':memory:')) as db:
        db.execute('CREATE TABLE features(id, revision, body)')
        db.execute('CREATE TABLE metadata(key,value)')
        cafe = {'kind':'cafe'}
        entrance = dict(kind='entrance',status='verified',parent_id='cafe',geometry=dict(type='LineString',points=[(5,-1),(5,1)]))
        for name, feature in [('cafe',cafe),('entrance',entrance)]:
            db.execute('INSERT INTO features VALUES(?,1,?)',(name,json.dumps(feature)))
        camera = dict(width=600,fx=400,cx=300,camera_to_base=[[0,0,1,0],[-1,0,0,0],[0,-1,0,0]])
        db.execute('INSERT INTO metadata VALUES(?,?)',('camera_model',json.dumps(camera)))
        catalog = SimpleNamespace(semantic=SimpleNamespace(connect=lambda:contextlib.nullcontext(db)),fingerprint='correct')
        task = dict(references=[dict(id='entrance',revision=1)],relation='target',max_camera_distance_m=8.)
        plan = dict(map_fingerprint='correct',frame_id='map',observation_task=task,samples=entrance['geometry']['points'])
        photo = dict(sample_ids=[0,1],pose=dict(x=0,y=0,yaw=0))
        assert measure_cafe_frontage(catalog, plan, photo)['within_view']
        assert not measure_cafe_frontage(catalog, plan, {**photo,'pose':dict(x=-20,y=0,yaw=0)})['within_view']
        assert not measure_cafe_frontage(catalog, plan, {**photo,'pose':dict(x=0,y=0,yaw=math.pi)})['within_view']
        assert measure_cafe_frontage(catalog, {**plan,'map_fingerprint':'old'}, photo) is None
        assert measure_cafe_frontage(catalog, plan, {**photo,'sample_ids':[0]}) is None
        assert measure_cafe_frontage(catalog, plan, {**photo,'sample_ids':[0,999]}) is None
        stale_task = {**task,'references':[dict(id='entrance',revision=2)]}
        assert measure_cafe_frontage(catalog, {**plan,'observation_task':stale_task}, photo) is None
        db.execute('DELETE FROM metadata')
        assert measure_cafe_frontage(catalog, plan, photo) is None


@pytest.mark.parametrize('candidate_state,expected_tag', [
    ('installed_vision','preferred'),('missing','base'),('text_only','base'),
])
def test_optional_local_vision_tag_probes_metadata_without_loading_missing_models(monkeypatch, candidate_state, expected_tag):
    from campus_mission import local_ai

    probes, calls = [], []
    def show(path, body, timeout):
        assert path == '/api/show'
        tag = body['model']
        probes.append(tag)
        if tag == 'preferred' and candidate_state == 'missing':
            raise RuntimeError('missing')
        caps = ['completion'] if tag == 'preferred' and candidate_state == 'text_only' else ['vision','completion']
        return dict(capabilities=caps, model_info={'general.architecture':'test','test.block_count':24})
    async def respond(body, thermal, **kwargs):
        calls.append(body['model'])
        assert body['options']['num_gpu'] == 4
        return {'done':True,'message':{'content':'{}'}}, body['options']
    monkeypatch.setattr(local_ai,'rpc',show)
    monkeypatch.setattr(local_ai,'inference_image',lambda url:'encoded')
    monkeypatch.setattr(local_ai,'_gpu_request',respond)
    payload = dict(model='base',instructions='inspect',_preferred_vision_model='preferred',
                   input=[{'role':'user','content':[{'type':'input_image','image_url':'encoded'}]}],
                   text={'format':{'schema':{'type':'object'}}})
    asyncio.run(local_ai.local_request(payload))
    assert probes == (['preferred'] if expected_tag=='preferred' else ['preferred','base'])
    assert calls == [expected_tag]


@pytest.mark.parametrize('surface,edges,interior,basis', [
    ('driving_aisle','two_edges_of_one_stall','unobstructed_to_back','unclear'),
    ('marked_stall_in_parking_row','no_two_stall_edges','unobstructed_to_back','unclear'),
    ('marked_stall_in_parking_row','two_edges_of_one_stall','car_or_other_obstacle','only_occupied_visible'),
    ('marked_stall_in_parking_row','two_edges_of_one_stall','unobstructed_to_back','visible_empty_bay'),
])
def test_parking_survey_requires_evidence_of_one_available_bay(surface,edges,interior,basis):
    from campus_mission.visual_observation import parking_view_result
    assert parking_view_result(dict(surface=surface,boundaries=edges,interior=interior))['basis']==basis


def test_uncertain_photo_report_requires_its_visual_cue_and_no_business_status_in_reason():
    from campus_mission.visual_observation import grounded_reason
    dim = {'basis':'unclear','evidence':['실내 조명이 켜져 있어요.']}
    assert grounded_reason(dim,'유리 너머에 불빛이 보여요.')
    assert not grounded_reason(dim,'조명이 켜져 있어 가게가 문을 연 상태임을 알 수 있어요.')
    assert not grounded_reason(dim,'사람들이 주문하고 있어요.')
    lane = {'basis':'unclear','evidence':['비어 보이는 바닥이 차량 통로로 이어져요.']}
    assert grounded_reason(lane,'사진에서 빈 곳은 차가 다니는 통로로 보여요.')
    assert not grounded_reason(lane,'사진에 표시된 주차면이 있어요.')


def test_fine_text_question_uses_detail_while_scene_status_can_use_fast_view():
    async def run():
        ai=AI()
        ai.provider='ollama'
        calls=[]
        async def mock(payload):
            calls.append(payload)
            data=({'view':'interior_details_visible','lighting':'interior_lit','activity':'unclear','setup':'unclear'}
                  if len(calls)==1 else {'verdict':'uncertain','summary':'글자를 읽기 어려워요.','evidence':[],'limitations':[]})
            return {'output':[{'type':'message','content':[{'type':'output_text','text':json.dumps(data)}]}]}
        ai.request=mock
        photo={'jpeg':'test','stamp':1.,'image_detail':'fine_detail'}
        await ai._analyze_view('카페가 영업 중인지 봐줘','파라다이스카페',[photo])
        await ai._analyze_view('영업시간 표지에 적힌 글씨를 읽어줘','파라다이스카페',[photo])
        assert calls[0]['_overview_vision'] and '_overview_vision' not in calls[1]
    asyncio.run(run())
