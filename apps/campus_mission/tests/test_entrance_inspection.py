"""Planning and camera scope for the recorded campus entrance inspection."""
import asyncio
import math

import pytest

from campus_mission.map_reasoning import build_context, confirmed_candidate, propose
from campus_mission.observation_task import EntranceAreaRequired
from campus_mission.plan_preview import preview_plan
from test_map_reasoning import setup_manager
from test_mission import config

# Web event a01ff327-17db-4fd3-946c-275bf85646d6.
UTTERANCE='지금 청운관 정문쪽에 사람이 많은지 확인하고싶어'
OBJECTIVE='청운관 정문 주변 사람 수 확인'


def test_recorded_nearby_inspection_uses_saved_view_and_only_analyzes_captured_pixels(config):
    async def run():
        m=setup_manager(config)
        place=m.catalog.places['nuri']
        place.name='청운관'
        place.note='정문'
        decision={'task':'inspect','place_id':place.id,'question':OBJECTIVE}
        seen=[]
        async def analyze(question,name,photos):
            seen.append((question,name,len(photos)))
            return {'verdict':'uncertain','summary':'사진의 시야가 좁아요.','limitations':[]}
        m.ai.analyze=analyze
        try:
            assert build_context(m,UTTERANCE,decision=decision) is None
            p=await preview_plan(m,decision,UTTERANCE,compute_route=False)
            assert p['approval']=='destination_pending' and p['plan']['source']=='registered_place'
            assert [s['pose'] for s in p['plan']['stops']]==[place.observation_pose.model_dump()]
            assert not m.history() and not seen and not m.bridge.calls
            await m.start({**decision,'request_key':'saved-inspection'},approved_plan=p['plan'])
            await m.runner
            mission=m.history()[0]
            ops=[op for op,_ in m.bridge.calls]
            assert mission['state']=='succeeded' and ops.index('navigate')<ops.index('capture')
            assert len(seen)==1 and seen[0][1:] == ('청운관',2)
            assert '시야 밖' in seen[0][0] and OBJECTIVE in seen[0][0]
            assert mission['result']['coverage_scope']=='user_destination_view_only' and mission['result']['limitations']
        finally:await m.close()
    asyncio.run(run())


@pytest.mark.parametrize('text,area',[
    ('정문 근처에 대기 중인 사람이 있는지 봐줘',False),
    ('정문 인근에 보이는 사람 모두 몇 명이야?',False),
    ('정문 주변 20m 범위 전체를 확인해 줘',True),
    ('정문 주변을 둘러보고 사람을 찾아줘',True),
    ('정문 양쪽 모두에서 사진을 찍어 줘',True),
    ('정문 주변 반경 20미터 전체 말고 정문 앞 한 지점만 봐줘',False),
    ('정문 주변 전체에서 차 말고 사람만 봐줘',True),
])
def test_explicit_spatial_scope_comes_from_operator_not_condensed_objective(config,text,area):
    async def run():
        m=setup_manager(config)
        place=m.catalog.places['nuri']
        place.name='청운관';place.note='정문'
        try:
            objective=OBJECTIVE if area else '청운관 정문 주변 반경 10m 전체 관찰'
            request={'task':'inspect','place_id':place.id,'question':objective}
            if area:
                result=await preview_plan(m,request,'청운관 '+text,compute_route=False)
                plan=result['plan']
                assert result['approval']=='destination_pending'
                assert plan['source']=='suggested_observation_area' and len(plan['stops'])>=2
                facts=plan['observation_task']
                assert facts['anchor_source']=='registered_entrance' and facts['coverage_scope']=='mapped_visible_area_only'
                poses=[(s['pose']['x'],s['pose']['y']) for s in plan['stops']]
                assert all(math.dist((place.observation_pose.x,place.observation_pose.y),p)<=facts['search_distance_m'] for p in poses)
                assert all(math.dist(a,b)>=2 for i,a in enumerate(poses) for b in poses[i+1:])
            else:
                result=await preview_plan(m,request,'청운관 '+text,compute_route=False)
                assert result['plan']['source']=='registered_place'
            assert not m.bridge.calls and not m.history()
        finally:await m.close()
    asyncio.run(run())


def test_unregistered_door_offers_one_confirmable_view_but_never_collapses_requested_area(config):
    async def run():
        m=setup_manager(config)
        decision={'task':'inspect','place_id':'sem_building','question':OBJECTIVE}
        try:
            pending=await propose(m,m.ai,UTTERANCE,decision=decision)
            assert pending['task']=='inspect' and len(pending['options'])==1 and not m.bridge.calls
            option=pending['options'][0]
            assert option['approximate'] and not option['entrance_verified']
            chosen=confirmed_candidate(m,pending,option)
            p=await preview_plan(m,chosen,UTTERANCE,compute_route=False)
            assert p['plan']['stops'][0]['pose'].items() >= option['position'].items()
            assert p['plan']['observation_task']['coverage_scope']=='user_destination_view_only'
            broad='청운관 정문 주변 반경 20 m 전체를 확인해줘'
            assert await propose(m,m.ai,broad,decision=decision) is None
            area=await preview_plan(m,decision,broad,compute_route=False)
            assert area['plan']['source']=='suggested_observation_area'
            assert area['plan']['observation_task']['anchor_source']=='estimated_entrance_approach'
            assert len(area['plan']['stops'])>=2
            m.catalog.occupancy[:]=100
            m.catalog._semantic_clearance=None
            # There is no known-free area around the saved entrance.
            saved=m.catalog.places['nuri'];saved.name='청운관';saved.note='정문'
            with pytest.raises(EntranceAreaRequired) as no_area:
                await preview_plan(m,{**decision,'place_id':'nuri'},broad,compute_route=False)
            assert no_area.value.objective==broad and no_area.value.task=='inspect'
            assert m.ai.calls==1 and not m.history() and not m.bridge.calls
        finally:await m.close()
    asyncio.run(run())


def test_area_inspection_total_two_photos_keeps_scope_through_arrival_and_analysis(config):
    async def run():
        m=setup_manager(config)
        saved=m.catalog.places['nuri'];saved.name='청운관';saved.note='정문'
        text='청운관 정문 주변 반경 4미터 전체를 보고 사진 총 두 장 찍어서 사람이 얼마나 많은지 알려줘'
        request={'task':'inspect','place_id':saved.id,'question':'청운관 정문 주변 사람 수 확인'}
        analyzed=[]
        async def analyze(question,name,photos):
            analyzed.append((question,len(photos)))
            return {'verdict':'uncertain','summary':'촬영된 장면에서 일부를 볼 수 있어요.','limitations':[]}
        m.ai.analyze=analyze
        try:
            preview=await preview_plan(m,request,text,compute_route=False)
            plan=preview['plan']
            assert plan['photo_quantity']=={'count':2,'scope':'total'}
            assert plan['photo_count']==1 and len(plan['stops'])==2
            assert not m.bridge.calls and not analyzed
            await m.start({**request,'quantity_text':text,'request_key':'area-two'},approved_plan=plan)
            await m.runner
            mission=m.history()[0]
            assert mission['state']=='succeeded' and len(mission['photos'])==2
            motions=[op for op,_ in m.bridge.calls if op in ('navigate','capture')]
            assert motions==['navigate','capture','navigate','capture']
            assert len(analyzed)==1 and analyzed[0][1]==2 and '합산' in analyzed[0][0]
            assert mission['result']['coverage_scope']=='mapped_visible_area_only' and mission['result']['limitations']
        finally:await m.close()
    asyncio.run(run())
