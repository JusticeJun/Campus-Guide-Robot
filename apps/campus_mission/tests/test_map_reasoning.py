import asyncio
import copy

import pytest

from campus_mission.ai import AI
from campus_mission.conversation import Conversation
from campus_mission.manager import Manager
from campus_mission.map_reasoning import build_context, intent_priors, propose
from campus_mission.place_clarification import confirmed_decision, selection
from campus_mission.semantic import Feature, Geometry, Evidence, ObservationPlanner
from test_mission import catalog, config, FakeBridge, FakeAI
from test_semantic import calibrated


def setup_manager(config):
    c=calibrated(catalog(config))
    c.semantic.save(Feature(id='sem_building',name='청운관',kind='building',
        geometry=Geometry(type='Polygon',points=[(-1.,-1.),(1.,-1.),(1.,1.),(-1.,1.),(-1.,-1.)]),
        evidence=[Evidence(source='display.yaml',method='display_prior')]))
    class ThinkingAI(FakeAI):
        progress=lambda *args:None
        calls=0
        async def choose_map_candidates(self,text,context):
            self.calls+=1
            assert context['anchors'][0]['name']=='청운관'
            return {'candidate_ids':[context['options'][0]['id']],
                    'reply':'청운관 주변에서 로버가 설 공간이 있는 길 쪽을 골랐어요. 지도에 표시한 곳이 맞나요?'}
        async def interpret(self,*args,**kwargs):
            return dict(task='clarify',place_id='',reply='지도 근거가 부족해요.')
    return Manager(c,FakeBridge(),ThinkingAI(),config['data_dir'])


def test_unknown_door_uses_building_map_and_llm_choice_without_registration(config):
    async def run():
        m=setup_manager(config)
        before=[f.model_dump() for f in m.catalog.semantic.features()]
        p=await propose(m,m.ai,'청운관 정문으로 가서 사진 찍어줘')
        assert p and p['inferred'] and len(p['options'])==1 and m.ai.calls==1
        o=p['options'][0]
        assert o['approximate'] and not o['entrance_verified']
        assert ObservationPlanner(m.catalog).free(**o['position'])
        assert not (-1<=o['position']['x']<=1 and -1<=o['position']['y']<=1)
        assert not m.bridge.calls and not m.history()
        assert before==[f.model_dump() for f in m.catalog.semantic.features()]
        await m.close()
    asyncio.run(run())


def test_pin_confirmation_preserves_photo_and_computes_route_without_motion(config):
    async def run():
        m=setup_manager(config);c=Conversation(m,None,m.ai)
        await c.submit('청운관 정문으로 가서 사진 찍어줘','suggest-map','thread');await c.task
        p=c.clarification('thread');assert p
        pos=copy.deepcopy(p['options'][0]['position'])
        assert c.preview('thread') is None and not m.bridge.calls
        await c.submit('맞아','accept-pin','thread');await c.task
        plan=c.preview('thread')
        assert plan and plan['decision']['task']=='photograph',c.history('thread')[-1]['text']
        assert plan['decision']['map_target']==pos
        assert plan['plan']['stops'][0]['pose']['x']==pos['x']
        assert plan['plan']['stops'][0]['pose']['y']==pos['y']
        assert plan['approval']=='pending'
        assert any(op=='plan' for op,_ in m.bridge.calls)
        assert not any(op in ('navigate','prepare_vehicle','capture') for op,_ in m.bridge.calls)
        assert not m.history()
        await c.close();await m.close()
    asyncio.run(run())


def test_tampered_or_stale_map_candidate_cannot_become_destination(config):
    async def run():
        m=setup_manager(config);p=await propose(m,m.ai,'청운관 정문 사진 찍어줘')
        tampered=copy.deepcopy(p);tampered['options'][0]['position']['x']+=.1
        with pytest.raises(ValueError,match='좌표가 바뀌'):
            confirmed_decision(m,tampered,tampered['options'][0]['id'])
        stale=copy.deepcopy(p);stale['display_revision']='different'
        with pytest.raises(ValueError,match='지도 표시'):
            confirmed_decision(m,stale,stale['options'][0]['id'])
        await m.close()
    asyncio.run(run())


@pytest.mark.parametrize('text',['모르는건물 입구 사진 찍어줘','청운관 정문 가지 마','만약 청운관으로 가면?','청운관 주변 주차장에 자리 있어?'])
def test_missing_map_evidence_or_non_action_does_not_invent_point(config,text):
    async def run():
        m=setup_manager(config)
        assert build_context(m,text) is None
        assert not m.bridge.calls
        await m.close()
    asyncio.run(run())


def test_registered_main_entrance_keeps_saved_pose_without_extra_model(config):
    async def run():
        m=setup_manager(config)
        p=m.catalog.places['nuri'];p.name='청운관';p.note='정문'
        assert build_context(m,'청운관 정문 사진 찍어줘') is None
        assert m.ai.calls==0
        await m.close()
    asyncio.run(run())


def test_named_correction_keeps_replacement_registered_gate(config):
    async def run():
        m=setup_manager(config)
        place=m.catalog.places['nuri'];place.name='누리관';place.note='정문'
        text='아, 청운관 말고 누리관 정문이야. 사진은 그대로 부탁해.'
        decision={'task':'photograph','place_id':place.id,'question':text}
        assert build_context(m,text,decision=decision) is None
        from campus_mission.plan_preview import preview_plan
        preview=await preview_plan(m,decision,text,compute_route=False)
        assert preview['plan']['source']=='registered_place'
        assert preview['plan']['stops'][0]['pose']==place.observation_pose.model_dump()
        await m.close()
    asyncio.run(run())


@pytest.mark.parametrize('word',['입구','옆문','측문'])
def test_saved_building_does_not_supply_coordinates_for_an_unsaved_door(config,word):
    async def run():
        m=setup_manager(config)
        place=m.catalog.places['nuri'];place.name='청운관';place.category='building';place.note=''
        assert build_context(m,'청운관으로 가줘') is None
        context=build_context(m,f'청운관 {word}에서 사진 찍어줘',decision={
            'task':'photograph','place_id':place.id,'question':'청운관에서 사진 촬영'})
        assert context and context['task']=='photograph'
        assert all(o['approximate'] and not o['entrance_verified'] and word in o['name']
                   for o in context['options'])
        assert all(ObservationPlanner(m.catalog).free(**o['position']) for o in context['options'])
        await m.close()
    asyncio.run(run())


def test_side_door_prefers_matching_registered_waypoint_without_substituting_front_door(config):
    async def run():
        m=setup_manager(config)
        place=m.catalog.places['nuri'];place.name='청운관';place.note='정문';place.category='building_entrance'
        context=build_context(m,'청운관 옆문에 가서 사진 찍어줘',decision={
            'task':'photograph','place_id':place.id,'question':'청운관 입구에서 촬영'})
        assert context and all('옆문' in o['name'] for o in context['options'])
        place.note='측문'
        assert build_context(m,'청운관 옆문에서 사진 찍어줘') is None
        assert build_context(m,'청운관 입구에서 사진 찍어줘') is None
        await m.close()
    asyncio.run(run())


@pytest.mark.parametrize('missing',['building_geometry','free_approach'])
def test_unknown_side_entrance_retains_task_for_manual_point_without_using_old_destination(config,monkeypatch,missing):
    async def run():
        m=setup_manager(config);m.ai.model_dialogue=True
        saved=m.catalog.places['nuri'];saved.name='청운관';saved.note='정문'
        if missing=='building_geometry':
            monkeypatch.setattr(m.catalog.semantic,'features',lambda:[])
        else:
            monkeypatch.setattr(ObservationPlanner,'free',lambda *args:False)
        c=Conversation(m,None,m.ai)
        from campus_mission.plan_preview import preview_plan
        old=await preview_plan(m,{'task':'navigate','place_id':saved.id},'이전 목적지',compute_route=False)
        c.save_plan('thread',{**old,'request_key':'previous'})
        async def interpret(*args,**kw):
            return {'task':'clarify','requested_task':'photograph','place_id':saved.id,
                    'question':'청운관 입구에서 사진 촬영','reply':'입구 위치를 확인해볼까요?'}
        m.ai.interpret=interpret
        await c.submit('청운관 옆문에서 사진 찍어줘','side-door','thread');await c.task
        view=c.map_view('thread')
        assert view['preview'] is None and view['clarification'] is None
        assert view['map_context']['id']=='side-door' and view['map_context']['task']=='photograph'
        assert '옆문' in view['map_context']['question'] and c.history('thread')[-1]['role']=='system'
        assert not m.bridge.calls and not m.history()
        await c.close();await m.close()
    asyncio.run(run())


def test_model_decision_controls_map_reasoning_instead_of_command_wording(config):
    async def run():
        m=setup_manager(config)
        priors=intent_priors(m,'청운관 쪽에서 부탁한 거 이어서 해줄래?')
        assert len(priors)==1 and priors[0].id=='sem_building'
        assert '미확정' in priors[0].note and not hasattr(priors[0],'pose')
        decision={'task':'photograph','place_id':'sem_building',
                  'question':'청운관 입구 부근의 사진 촬영'}
        context=build_context(m,'그 부탁 이어서 해줄래?',decision=decision)
        assert context and context['task']=='photograph'
        # A condensed objective can omit the anchor the model identified in the request.
        condensed=build_context(m,'청운관 입구 부탁해요',decision={**decision,'question':'입구에서 사진 촬영'})
        assert condensed and condensed['anchors'][0]['id']=='sem_building'
        assert build_context(m,'청운관 정문으로 가서 사진 찍어줘라는 말이야',
                             decision={'task':'chat'}) is None
        assert not m.bridge.calls
        await m.close()
    asyncio.run(run())


def test_candidate_selection_cannot_change_the_requested_photo_to_another_task(config):
    async def run():
        m=setup_manager(config)
        async def choose(text,context):
            return {'candidate_ids':[context['options'][0]['id']], 'reply':'이 위치가 맞나요?', 'task':'navigate'}
        m.ai.choose_map_candidates=choose
        offer=await propose(m,m.ai,'청운관 정문에서 사진 찍어줘')
        assert offer['task']=='photograph'
        assert confirmed_decision(m,offer,offer['options'][0]['id'])['task']=='photograph'
        await m.close()
    asyncio.run(run())


def test_access_evidence_uses_nearby_display_surfaces_and_verified_linked_doors_only():
    from types import SimpleNamespace
    from shapely.geometry import Point
    from campus_mission.map_reasoning import _approach_evidence
    def door(x,parent='',connected=None,status='verified'):
        return SimpleNamespace(kind='entrance',status=status,parent_id=parent,connects_to=connected or [],
                               geometry=Geometry(type='Point',points=[(x,0.)]))
    doors=[door(1.,'other'),door(2.,'building',status='draft'),door(3.,connected=['building'])]
    display={'regions':[{'kind':'walkway','points':[[-1,-1],[1,-1],[0,1]]},
                        {'kind':'plaza','points':[[100,100],[102,100],[101,103]]}]}
    catalog=SimpleNamespace(display=display,semantic=SimpleNamespace(features=lambda:doors))
    surfaces,entries=_approach_evidence(catalog,{'id':'building','shape':Point(0.,0.)})
    assert [kind for kind,_ in surfaces]==['walkway']
    assert entries.equals(Point(3.,0.))


@pytest.mark.parametrize('tool_id',['sem_cafe','sem_door'])
def test_cafe_opening_inspection_prefers_surveyed_child_to_campus_artwork(config,tool_id):
    from test_model_dialogue_controls import ModelAI, response
    from test_semantic import feature
    async def run():
        c=calibrated(catalog(config))
        c.semantic.save(Feature(id='sem_cafe',name='테스트카페',kind='cafe',
            geometry=Geometry(type='Polygon',points=[(-1.,-1.),(1.,-1.),(1.,1.),(-1.,1.),(-1.,-1.)]),
            evidence=[Evidence(source='display.yaml',method='display_prior')]))
        c.semantic.save(feature(fid='sem_door',name='테스트카페 유리 출입부',parent_id='sem_cafe',
                               geometry_type='LineString',points=[(-1.,1.2),(1.,1.2)]))
        ai=ModelAI(response('inspect',place_id=tool_id,question='테스트카페 영업 상태 확인',reply='지도에 표시한 카페 입구가 맞나요?'))
        async def no_inference(*_args,**_kwargs):
            raise AssertionError('The cafe has a surveyed door; do not select a guessed point')
        ai.choose_map_candidates=no_inference
        bridge=FakeBridge()
        m=Manager(c,bridge,ai,config['data_dir'])
        chat=Conversation(m,None,ai)
        try:
            await chat.submit('안녕 백경아 테스트카페 지금 영업중인지 아닌지 확인좀 해줄래?','ask-cafe','thread')
            await chat.task
            review=chat.preview('thread')
            assert review and review['approval']=='destination_pending'
            plan=review['plan']
            assert plan['target_name']=='테스트카페 유리 출입부' and plan['observation_task']['references']==[{'id':'sem_door','revision':1}]
            assert plan['sample_coverage']==1 and chat.clarification('thread') is None
            assert len(ai.turns)==1 and not m.history() and not bridge.calls
            await chat.confirm_destination('thread','ask-cafe',chat.review_id(review));await chat.task
            routed=chat.preview('thread')
            assert routed['approval']=='pending' and [op for op,_ in bridge.calls]==['plan']
            await chat.execute_plan('thread','ask-cafe',chat.review_id(routed));await chat.task
            mission=m.history()[0]
            goals=[params['pose'] for op,params in bridge.calls if op=='navigate']
            assert goals==[s['pose'] for s in plan['stops']]
            assert mission['task']=='inspect' and mission['state']=='succeeded' and mission['photos']
            assert mission['result']['verdict']=='uncertain'
        finally:
            await chat.close();await m.close()
    asyncio.run(run())


def test_current_artwork_and_measured_buildings_take_priority_over_history(config):
    async def run():
        m = setup_manager(config)
        try:
            m.catalog.display = {
                'revision': 'test',
                'labels': [dict(kind='building', name=name, x=x, y=0)
                           for name, x in [('청운관', 0), ('미래관', 5), ('과학관', 10)]],
                'regions': [dict(kind='building', points=[(x-1,-1),(x+1,-1),(x+1,1),(x-1,1)])
                            for x in (0, 5, 10)]}
            prior = [{'role':'user', 'content':'과학관을 보고 싶어.'}]
            places = intent_priors(m, '청운관과 미래관 사이로 가 줘.', prior)
            assert [(p.id,p.name) for p in places] == [('sem_building','청운관'),('label_미래관','미래관')]
            assert intent_priors(m, '미래관 쪽이야.', prior)[0].name == '미래관'
        finally:
            await m.close()
    asyncio.run(run())
