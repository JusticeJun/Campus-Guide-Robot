import asyncio

import pytest

from campus_mission.conversation import Conversation
from campus_mission.manager import Manager
from campus_mission.photo_policy import PhotoQuantityError, captures_per_stop, requested_quantity, reviewed_count
from test_mission import FakeBridge, catalog, config, request
from test_model_dialogue_controls import ModelAI, response


@pytest.mark.parametrize('utterance,quantity', [
    ('누리관에 가서 영업 중인지 확인해줘', None),
    ('누리관에 가서 사진 두 장 찍고 영업 중인지 확인해줘', {'count':2,'scope':'total'}),
])
def test_pending_inspection_exposes_only_user_requested_capture_counts(config, utterance, quantity):
    from campus_mission.local_dialogue import model_context
    from test_model_dialogue_controls import dialogue_state

    async def run():
        ai = ModelAI(response('inspect',place_id='nuri',question='누리관 영업 상태 확인'),
                     response('status'))
        manager = Manager(catalog(config),FakeBridge(),ai,config['data_dir'])
        chat = Conversation(manager,None,ai)
        await chat.submit(utterance,'propose','thread')
        await chat.task
        assert chat.preview('thread')['plan']['photo_count'] == 2
        await chat.submit('지금 진행 상황이 어때?', 'status', 'thread')
        await chat.task
        state = dialogue_state(ai.turns[1])['pending_plan']
        facts = model_context(ai.turns[1][1])[1]['plan']
        for plan in (state, facts):
            assert not {'photos_per_stop','total_photos','photo_count'}.intersection(plan)
            assert plan.get('requested_photo_quantity') == quantity
        assert not manager.bridge.calls and not manager.history()
        await chat.close()
        await manager.close()
    asyncio.run(run())


@pytest.mark.parametrize('text,count,scope', [
    ('누리관에서 한 장 찍어줘', 1, 'total'),
    ('청운관 측문에 가서 사진 하나 찍어줄래?', 1, 'total'),
    ('사진을 둘 부탁해', 2, 'total'),
    ('사진 하나를 남겨줘', 1, 'total'),
    ('사진 두 개로 바꿔줘', 2, 'total'),
    ('사진 한 개 말고 사진 두 개 찍어줘', 2, 'total'),
    ('두 장 말고 한 장', 1, 'total'),
    ('사진 세 장 대신 한 장만 남겨줘', 1, 'total'),
    ('한 장은 아니고 두 장 찍어', 2, 'total'),
    ('세 장은 찍지 말고 두 장만 찍어줘', 2, 'total'),
    ('이번엔 두 장으로 바꿔줘', 2, 'total'),
    ('각 지점에서 사진 두 장', 2, 'per_stop'),
    ('관찰 지점당 사진 한 컷만 남겨줘', 1, 'per_stop'),
    ('관찰 지점마다 한 장 부탁해', 1, 'per_stop'),
    ('일단 한 장씩 찍어줘', 1, 'per_stop'),
    ('세 지점에서 합쳐서 총 사진 2장', 2, 'total'),
    ('“사진 5장”은 예시고 사진 한 장 찍어 줘', 1, 'total'),
    ('포스터 세 장을 찍어줘. 사진은 딱 1장만', 1, 'total'),
])
def test_requested_quantity(text,count,scope):
    assert requested_quantity('photograph',text)=={'count':count,'scope':scope}


@pytest.mark.parametrize('text', ['사진 셋 찍어줘','사진을 세 장만 찍어줘','사진 13장 부탁해','사진 0장',
                                   '지점마다 네 장씩', '사진 열한 장', '여기서 3장 촬영해','청운관으로 가서 3장의 사진을 찍어줘'])
def test_unsupported_quantity_cannot_fall_back_to_default(text):
    with pytest.raises(PhotoQuantityError,match='1장이나 2장'):
        requested_quantity('photograph',text)


@pytest.mark.parametrize('task,text', [
    ('navigate','사진 세 장은 찍지 말고 건물로 이동만 해줘'),
    ('inspect','안내판 세 장에 표시된 글자를 보고 알려줘'),
    ('analyze_last','지난번 사진 세 장을 봐줘'),
    ('chat','“사진을 세 장 찍어줘”가 인용이야'),
    ('photograph','안내판 세 장을 찍어 줘'),
    ('photograph','건물 하나를 골라서 사진 찍어줘'),
    ('photograph','장소 두 곳에서 사진 찍어줘'),
    ('inspect','기존 사진 하나에서 길이 막혔는지 알려줘'),
    ('photograph','친구가 “사진 7장 찍어줘”라고 했어. 나는 분수 사진 부탁해'),
])
def test_other_counts_do_not_create_a_capture_quantity(task,text):
    assert requested_quantity(task,text) is None


def test_scope_and_topology_match_the_actual_capture_loop():
    stops={'stops':[{},{}]}
    combined=requested_quantity('photograph','각 지점에 한 장씩, 총 두 장 부탁해')
    assert combined=={'count':1,'scope':'per_stop','total':2}
    assert captures_per_stop(combined,stops)==1
    with pytest.raises(PhotoQuantityError,match='전체 수량'):
        captures_per_stop(combined,{'stops':[{}]})
    for ambiguous in ('사진 한두 장','사진 1~2장 찍어줘'):
        with pytest.raises(PhotoQuantityError):
            requested_quantity('photograph',ambiguous)

    assert captures_per_stop({'count':2,'scope':'total'},stops)==1
    assert captures_per_stop({'count':1,'scope':'per_stop'},stops)==1
    assert captures_per_stop({'count':2,'scope':'per_stop'},stops)==2
    with pytest.raises(PhotoQuantityError, match='총 1장'):
        captures_per_stop({'count':1,'scope':'total'},stops)
    moving={'capture_mode':'on_route','stops':[{}, {}, {'role':'exit'}]}
    assert captures_per_stop(None,moving)==1
    assert captures_per_stop({'count':2,'scope':'total'},moving)==1
    with pytest.raises(PhotoQuantityError, match='이동 중'):
        captures_per_stop({'count':2,'scope':'per_stop'},moving)
    for invalid in (0,3,True,1.5):
        with pytest.raises(PhotoQuantityError):
            reviewed_count('photograph',{**stops,'photo_count':invalid})


def test_user_correction_wins_over_omitted_or_old_model_amount(config):
    async def run():
        ai=ModelAI(response('photograph',place_id='nuri',question='누리관 촬영'),
                   response('photograph',place_id='nuri',question='누리관에서 한 장 촬영'),
                   response('photograph',place_id='nuri',question='누리관에서 두 장 촬영'))
        bridge=FakeBridge()
        manager=Manager(catalog(config),bridge,ai,config['data_dir'])
        chat=Conversation(manager,None,ai)
        for key,utterance,count in [('first','누리관에서 사진 한 장만 찍어줘',1),
                                      ('change','이번엔 두 장으로 바꿔줘',2),
                                      ('final','두 장 말고 한 장 찍어줘',1)]:
            await chat.submit(utterance,key,'thread')
            await chat.task
            plan=chat.preview('thread')['plan']
            assert plan['photo_count']==count and plan['photo_quantity']=={'count':count,'scope':'total'}
            assert not bridge.calls and not manager.history()
        await chat.confirm_destination('thread','final')
        await chat.task
        await chat.execute_plan('thread','final')
        await chat.task
        assert manager.history()[0]['state']=='succeeded'
        assert sum(op=='capture' for op,_ in bridge.calls)==1
        await chat.close()
        await manager.close()
    asyncio.run(run())


def test_unsupported_user_amount_revokes_previous_approval_and_blocks_direct_manager(config):
    async def run():
        ai=ModelAI(response('photograph',place_id='nuri',question='누리관 촬영'),
                   response('photograph',place_id='nuri',question='누리관에서 두 장 촬영'))
        bridge=FakeBridge()
        manager=Manager(catalog(config),bridge,ai,config['data_dir'])
        chat=Conversation(manager,None,ai)
        await chat.submit('누리관에서 사진 두 장','first','thread')
        await chat.task
        await chat.confirm_destination('thread','first')
        await chat.task
        assert chat.preview('thread')['approval']=='pending'
        await chat.submit('수량을 바꿀게. 세 장 찍어줘','second','thread')
        await chat.task
        notice=chat.history('thread')[-1]
        assert notice['role']=='system' and '1장이나 2장' in notice['text']
        assert chat.preview('thread') is None and chat.map_context('thread') is None
        with pytest.raises(ValueError):
            await chat.execute_plan('thread','first')
        req={**request('photograph'),'question':'사진 세 장 찍어줘'}
        with pytest.raises(PhotoQuantityError):
            await manager.start(req)
        assert not manager.history()
        assert not any(op in ('prepare_vehicle','navigate','capture') for op,_ in bridge.calls)
        await chat.close()
        await manager.close()
    asyncio.run(run())


def test_natural_map_candidate_selection_keeps_count_even_if_model_omitted_it(config):
    from test_map_reasoning import setup_manager

    async def run():
        manager=setup_manager(config)
        manager.ai.model_dialogue=True
        model=ModelAI(response('photograph',place_id='sem_building',question='청운관 정문 사진 촬영'),
                      response('select_candidate',selection=1))
        manager.ai.interpret=model.interpret
        chat=Conversation(manager,None,manager.ai)
        await chat.submit('청운관 정문에서 한 장만 촬영해 줘','suggestion','thread')
        await chat.task
        assert chat.map_context('thread')['photo_quantity']=={'count':1,'scope':'total'}
        await chat.submit('응 그쪽으로','pick','thread')
        await chat.task
        assert chat.preview('thread')['plan']['photo_count']==1
        assert chat.preview('thread')['approval']=='pending'
        assert not any(op in ('navigate','capture','prepare_vehicle') for op,_ in manager.bridge.calls)
        await chat.close()
        await manager.close()
    asyncio.run(run())


def test_legacy_plan_with_substituted_count_loses_review_before_route_preparation(config):
    async def run():
        ai=ModelAI(response('photograph',place_id='nuri',question='누리관 촬영'))
        bridge=FakeBridge()
        manager=Manager(catalog(config),bridge,ai,config['data_dir'])
        chat=Conversation(manager,None,ai)
        await chat.submit('누리관 촬영','previous','thread')
        await chat.task
        legacy=chat.preview('thread')
        legacy['plan'].pop('photo_quantity')
        legacy['request']='누리관 사진 세 장 찍어줘'
        chat.save_plan('thread',legacy)
        visible=chat.map_view('thread')
        assert visible['preview'] is visible['map_context'] is None
        assert '1장이나 2장' in visible['map_notice']
        with pytest.raises(PhotoQuantityError):
            await chat.confirm_destination('thread','previous')
        assert not manager.history() and not bridge.calls
        await chat.close()
        await manager.close()
    asyncio.run(run())


@pytest.mark.parametrize('text,expected', [
    ('가서 사진 한 장만 찍고 그 사진으로 길 막혔는지 봐줘', 1),
    ('사진 하나 찍고 그걸로 입구가 보이는지 봐줘', 1),
    ('다시 가서 2장만 새로 촬영하고 확인해 줘', 2),
    ('어제 말했던 건물에 가서 사진 한 장 찍은 다음 확인해', 1),
    ('여기서 새로 찍을 사진은 한 장만, 입구 상태도 확인해 줘', 1),
    ('지난번에 사진 세 장 찍고 확인한 결과가 뭐야?', None),
    ('예전에 찍어 둔 사진 세 장에서 뭐가 보이는지 봐줘', None),
    ('사진 3장 찍어 둔 걸로 길이 막혔는지 확인해 줘', None),
    ('그 건물 안내판 세 장을 찍어서 글씨를 확인해줘', None),
    ('“사진 세 장을 찍고 확인해”라는 문구가 있는지 살펴봐', None),
    ('새 사진 한 장 찍지 말고 보관된 걸로 봐 줘', None),
    ('기존 사진 3장과 비교하려고 입구에서 한 장 찍고 확인해', 1),
])
def test_inspection_only_binds_explicit_fresh_capture(text,expected):
    result=requested_quantity('inspect',text)
    assert (result['count'] if result else None)==expected


def test_one_fresh_inspection_photo_then_analyze_saved_evidence_without_recapture(config):
    async def run():
        ai=ModelAI(response('inspect',place_id='nuri',question='누리관 길이 막혔는지 확인'),
                   response('analyze_last',reply='이 대화에서 저장한 사진을 확인할게요.'))
        analyzed=[]
        async def analyze(question,place,photos):
            analyzed.append([p['jpeg'] for p in photos])
            return {'verdict':'uncertain','summary':'사진에 보이는 구간만 확인했어요.','evidence':[],'limitations':[]}
        ai.analyze=analyze
        bridge=FakeBridge()
        manager=Manager(catalog(config),bridge,ai,config['data_dir'])
        chat=Conversation(manager,None,ai)
        await chat.submit('누리관에 가서 사진 한 장만 찍고 그 사진에서 길 막혔는지 봐줘','new','thread')
        await chat.task
        plan=chat.preview('thread')
        assert plan['decision']['task']=='inspect' and plan['plan']['photo_count']==1
        assert not bridge.calls and not analyzed
        await chat.confirm_destination('thread','new')
        await chat.task
        await chat.execute_plan('thread','new')
        await chat.task
        assert manager.history()[0]['state']=='succeeded' and len(manager.history()[0]['photos'])==1
        assert len(analyzed)==1 and len(analyzed[0])==1
        captures=[op for op,_ in bridge.calls if op in ('navigate','capture')]
        assert captures==['navigate','capture']
        await chat.submit('아까 찍은 사진 한 장으로 다시 봐줘','saved','thread')
        await chat.task
        assert analyzed==[analyzed[0],analyzed[0]]
        assert len(manager.history())==1 and [op for op,_ in bridge.calls if op in ('navigate','capture')]==captures
        await chat.close()
        await manager.close()
    asyncio.run(run())
