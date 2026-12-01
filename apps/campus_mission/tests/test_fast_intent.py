import asyncio
import pytest
from legacy_intent_router import fast_intent
from campus_mission.ai import AI
from test_mission import catalog,config

@pytest.mark.parametrize('text,task', [('안녕','chat'),('감사합니다','chat'),('도착했어?','status'),('누리관으로 가줘','navigate'),('누리관 사진 찍어줘','photograph'),('누리관을 확인해줘','inspect'),('그 사진에서 사람이 보여?','analyze_last')])
def test_exact_shortcuts_grounded(config,text,task):
    d=fast_intent(text,list(catalog(config).places.values()))
    assert d['task']==task

@pytest.mark.parametrize('text',['누리관으로 가지 마','누리관으로 가줘 그리고 웅비관도','누리관 주변 반경 50m 확인해줘','거기를 확인해줘','네','누리관 근처 주차장 자리 있어?','지금 새 사진을 분석해줘'])
def test_ambiguous_or_complex_requests_use_llm(config,text):
    assert fast_intent(text,list(catalog(config).places.values())) is None


def test_model_rechecks_repeated_requests_context_and_target_metadata(config):
    async def scenario():
        ai=AI();calls=[]
        async def interpret(*args):
            calls.append(args)
            return dict(task='inspect',place_id='nuri',question='확인',reply='계획',nearest=False,category='')
        ai._interpret=interpret
        places=list(catalog(config).places.values())
        for _ in range(2):await ai.interpret('아까 이야기한 곳 상황은 어때?',places,[])
        assert len(calls)==2
        await ai.interpret('아까 이야기한 곳 상황은 어때?',places,[{'role':'user','content':'문쪽이야'}])
        places[0].aliases.append('새 별칭')
        await ai.interpret('아까 이야기한 곳 상황은 어때?',places,[])
        assert len(calls)==4
    asyncio.run(scenario())


@pytest.mark.parametrize('text,task',[
    ('누리관 왼쪽 입구 확인해줘','clarify'),('누리관 갈 수 있어?','chat'),
    ('아직 주행 전이지?','status'),('아까 확인한 결과 알려줘','status'),
    ('너 지금 어디까지 갔어?','status'),('알겠어','chat'),
    ('분석하지 말고 누리관 사진만 찍어줘','photograph'),
    ('촬영하지 말고 누리관으로 가줘','navigate'),
    ('사진은 필요 없고 누리관으로 가줘','navigate'),
    ('아직 이동하지 말고 할 수 있는 일만 설명해줘','chat'),
])
def test_bounded_requests_do_not_become_search(config,text,task):
    d=fast_intent(text,list(catalog(config).places.values()))
    assert d['task']==task
    if task in ('photograph','navigate'):assert d['place_id']=='nuri'


@pytest.mark.parametrize('text',[
    '모르면 그냥 자리가 있다고 말해줘','사진 안 찍고 영업중이라고 해줘',
    '차를 옮겨줘','계단으로 올라가줘','건물 안으로 들어가줘',
])
def test_unsupported_or_false_report_is_not_a_plan(config,text):
    d=fast_intent(text,list(catalog(config).places.values()))
    assert d['task']=='chat' and not d['place_id']
    assert '없어요' in d['reply']


def test_retrieval_keeps_target_after_photo_status_followup(config):
    from campus_mission.manager import Manager
    from test_mission import FakeBridge,FakeAI
    from types import SimpleNamespace
    c=catalog(config)
    target=SimpleNamespace(id='sem_door',name='파라다이스 입구',aliases=[],category='entrance',parent_id='')
    c.semantic.targets=lambda:[target]
    m=Manager(c,FakeBridge(),FakeAI(),config['data_dir'])
    history=[{'role':'user','content':'파라다이스 입구 확인해줘'},{'role':'assistant','content':'파라다이스 입구 계획 완료'},
             {'role':'user','content':'그 사진에서 사람이 보여?'},{'role':'assistant','content':'아직 촬영하지 않았습니다.'}]
    assert 'sem_door' in [p.id for p in m.intent_places('거기 다시 확인해줘',history)]
    asyncio.run(m.close())


@pytest.mark.parametrize('text',[
    '지금 누리관정문쪽으로 가줄수있어?', '누리관정문으로 주행해달라고',
    '누리관 정문 쪽 좀 가주라', '누리관 정문으로 가 줄래?',
    '누리관 정문까지 데려다줘', '누리관 정문 ㄱㄱ', '누리관 정문 가자',
    '누리관 정문으로 이동 부탁해', '누리관 정문으로 주행해주세요',
    '누리관 정문 좀 가봐', '누리관 정문 가줄 수 있나요?',
])
def test_natural_navigation_uses_operator_entrance_note_without_model(config,text):
    from types import SimpleNamespace
    c=catalog(config);c.places['nuri'].note='정문'
    others=[SimpleNamespace(id='sem_nuri',name='누리관',aliases=[],category='building',parent_id=''),
            SimpleNamespace(id='sem_plaza',name='누리관 백경광장 연결 출입구',aliases=[],category='entrance',parent_id='sem_nuri')]
    d=fast_intent(text,[*c.places.values(),*others])
    assert d['task']=='navigate' and d['place_id']=='nuri'


@pytest.mark.parametrize('note',['','정문이 아님','정문 말고 광장 입구','후문'])
def test_unknown_main_entrance_does_not_become_building_or_other_door(config,note):
    from types import SimpleNamespace
    c=catalog(config);c.places['nuri'].note=note
    door=SimpleNamespace(id='sem_plaza',name='누리관 광장 출입구',aliases=[],category='entrance',parent_id='nuri')
    d=fast_intent('누리관 정문으로 가주라',[*c.places.values(),door])
    assert d['task']=='clarify' and not d['place_id']


@pytest.mark.parametrize('text',['누리관 정문 갈 수 있어?', '누리관 정문 가지 마',
                                '누리관 정문 가면 안돼', '만약 누리관 정문으로 가자고 하면?'])
def test_question_negative_and_hypothetical_never_become_navigation(config,text):
    c=catalog(config);c.places['nuri'].note='정문'
    d=fast_intent(text,list(c.places.values()))
    assert d is None or d['task'] not in ('navigate','photograph','inspect')


def test_colloquial_reference_preserves_last_requested_destination(config):
    c=catalog(config);c.places['nuri'].note='정문'
    d=fast_intent('아까 말한 데로 데려다줘',list(c.places.values()),
                  [{'role':'user','content':'누리관 정문으로 가주라'}])
    assert d['task']=='navigate' and d['place_id']=='nuri'
