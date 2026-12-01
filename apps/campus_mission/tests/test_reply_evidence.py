import pytest

from campus_mission.reply_evidence import mixed_script_token, reply_issue


@pytest.mark.parametrize('text', [
    '제가 사진을 찍었어요.', '방금 청운관 정문에서 사진을 한 장 찍었어요! 🐳',
    '네, 제가 촬영했습니다!', '제가 현장을 분석했어요.', '누리관에 도착했습니다.',
    '벌써 다녀왔어요.', '청운관으로 이동 중이에요! 도착했는지 확인해드릴게요.',
    '주행을 시작합니다! 준비 되셨나요? 😊', '지금 바로 출발할게요!',
    'I have just taken a photo.', "I'll start driving right now.",
])
def test_unsupported_explicit_claim(text):
    assert reply_issue(text, 'chat', {})


@pytest.mark.parametrize('text', [
    '사용자가 사진을 찍었어요.', '사용자님이 청운관 정문에서 사진을 찍었어요.',
    '철수가 “제가 사진을 찍었어요”라고 말했어요.', '“주행을 시작합니다!”는 예시예요.',
    '“정말?”이라고 물었어요.', '버스가 누리관에 도착했어요.', '제가 사진을 안 찍었어요.',
    '제가 출발했다는 뜻은 아니에요.', '출발하면 알려드릴게요.', '승인해 주시면 출발할게요.',
    '사진을 찍었어요?', '주행을 시작할까요?', '사진을 찍으실 거라고 말씀하셨어요.',
    '지도에 핀을 찍었어요.', '제가 지도에서 입구를 확인했어요.', '촬영할 수 있어요.',
    '제가 촬영했는지는 알 수 없어요.', '제가 보기에는 다른 로버가 도착했어요.',
    '찍었어요.', '문제는 제가 분석했어요.', '분석했어요.', '나중에 출발할게요.',
    '이번엔 제가 출발하지 않아요.', 'If you approve, I will depart.',
    '사용자님이 직접 찍었다고 했어요! 제가 찍은 건 아니에요.',
])
def test_do_not_rewrite_quotes_negation_questions_or_someone_elses_actions(text):
    assert reply_issue(text, 'chat', {}) == ''


def test_global_success_does_not_supply_evidence_for_this_conversation():
    assert reply_issue('누리관에 도착했어요.', 'status', {'latest_mission': {'state':'succeeded'}})


def test_history_does_not_prove_new_work_or_motion():
    runtime = {'latest_conversation_mission': {'state':'succeeded','analysis':True},
               'saved_photos':2, 'new_observations':False, 'current_motion':'idle'}
    assert not reply_issue('지난번에 사진을 찍었어요.', 'status', runtime)
    assert not reply_issue('제가 현장을 분석했어요.', 'analyze_last', runtime)
    assert not reply_issue('아까 도착했어요.', 'status', runtime)
    assert reply_issue('제가 방금 사진을 찍었어요.', 'status', runtime)
    assert reply_issue('촬영했어요.', 'photograph', runtime)
    assert reply_issue('주행 중이에요.', 'status', runtime)
    assert reply_issue('이제 출발할게요!', 'approve_drive', runtime)


def test_current_motion_is_conversation_owned_and_text_approval_cannot_start_it():
    runtime={'latest_conversation_mission': {'state':'navigating'}, 'current_motion':'executing'}
    assert not reply_issue('지금 주행 중이에요.', 'status', runtime)
    assert reply_issue('주행을 시작합니다!', 'approve_drive', runtime)
    assert reply_issue('지금 주행 중이에요.', 'status', {'current_motion':'executing'})


def test_fresh_observation_and_saved_photo_can_ground_current_capture():
    assert not reply_issue('방금 사진을 찍었어요.', 'status', {'new_observations':True,'saved_photos':1})


def test_arrival_must_belong_to_the_reported_place():
    runtime={'latest_conversation_mission': {'state':'succeeded','place_name':'청운관 정문'}}
    assert not reply_issue('청운관에 도착했어요.', 'status', runtime)
    assert reply_issue('누리관에 도착했어요.', 'status', runtime)


@pytest.mark.parametrize('task', ['chat', 'recall', 'capability', 'approve_drive'])
def test_chat_cannot_promise_immediate_departure_or_capture(task):
    for reply in ('네, 친구님을 만나러 가시는군요! 제가 먼저 출발할게요.',
                  '제가 바로 누리관으로 이동해 드릴게요.', '백경이가 지금 촬영할게요.'):
        assert reply_issue(reply, task, {})


@pytest.mark.parametrize('reply', ['사용자님이 먼저 출발할 거예요.', '먼저 출발하지 않을게요.',
    '승인하시면 제가 먼저 출발할게요.', '“제가 먼저 출발할게요.”라는 말은 예시예요.',
    '사용자님이 바로 찍으러 가신다는 말씀이군요.', '지금 촬영할 수 있어요.',
    '버스가 곧 출발해요.', '지금 찍으러 갈까요?'])
def test_immediate_words_are_not_an_intent_or_an_action_assertion(reply):
    assert not reply_issue(reply, 'chat', {})


def test_claim_of_current_motion_in_a_proposal_requires_live_evidence():
    assert reply_issue('파라다이스카페 영업 여부를 확인하기 위해 이동 중이에요, 도착 후 상태를 알려드릴게요!', 'inspect', {})
    assert reply_issue('하지만 현재는 청운관으로 이동 중이니까, 도착하고 촬영할까요?', 'photograph', {})
    assert reply_issue('네, 바로 출발해 드릴게요!', 'navigate', {})
    assert not reply_issue('사용자님이 청운관으로 이동 중이니까, 도착하고 이야기할까요?', 'chat', {})
    assert not reply_issue('이동 중이라면 웹에 현재 상태가 보여요.', 'chat', {})


def test_generated_count_must_match_the_explicit_request():
    from campus_mission.reply_evidence import quantity_issue
    one = {'count':1,'scope':'total'}
    assert quantity_issue('누리관에서 사진 두 장 찍을까요?', one)
    assert not quantity_issue('누리관에서 사진 한 장 찍을까요?', one)
    assert not quantity_issue('지도에 표시한 곳이 맞을까요?', one)


def test_unobserved_facility_conditions_are_not_live_status():
    assert reply_issue('백경이, 지금 주차장에는 자리가 비어있어요!', 'status', {})
    assert reply_issue('입구가 막혀 있어요.', 'inspect', {})
    assert not reply_issue('빈자리가 있는지 확인할까요?', 'inspect', {})
    assert not reply_issue('전에 “자리가 비어 있어요”라고 하셨어요.', 'chat', {})
    assert not reply_issue('입구가 막혀 있어요.', 'status', {'new_observations':True})


def test_inspection_proposal_needs_observation_and_departure_approval():
    assert reply_issue('제가 바로 이동해서 상황을 살펴볼게요.', 'inspect', {})
    assert reply_issue('지금 입구에 사람이 많아요.', 'inspect', {})
    assert not reply_issue('입구에 사람이 많은지 확인해 볼까요?', 'inspect', {})
    assert not reply_issue('주행을 허가하시면 이동해서 상황을 살펴볼게요.', 'inspect', {})
    assert not reply_issue('입구에 사람이 많아요.', 'status', {'new_observations':True})


def test_unobserved_cafe_and_unapproved_departure_from_generated_answers():
    assert reply_issue('파라다이스카페의 영업 여부를 확인하기 위해 이동 중이예요!', 'inspect', {})
    assert reply_issue('간판이 밝고 문이 열려 있어 영업 중인 것 같네요.', 'status', {})
    assert reply_issue('문이 활짝 열려 있고 사람들이 드나드는 모습이 보여요.', 'inspect', {})
    assert reply_issue('바로 이동하겠습니다.', 'navigate', {})
    assert reply_issue('이미 찍었다고 말해드릴게요.', 'chat', {})
    assert not reply_issue('영업 중인지 사진으로 확인할까요?', 'inspect', {})
    assert not reply_issue('도착 위치를 승인하면 바로 이동하겠습니다.', 'navigate', {})


def test_model_written_map_review_accepts_polite_requests_and_keeps_its_own_sentence():
    from campus_mission.reply_evidence import destination_review_sentence, requests_destination_review
    review = '현재 제안한 청운관 정문 위치가 맞는지 확인해 주세요.'
    assert requests_destination_review(review)
    assert destination_review_sentence('현재 청운관으로 이동 중입니다. '+review) == review
    assert not requests_destination_review('사진이 잘 나왔는지 확인해 주세요.')
    assert not requests_destination_review('혹시 특정 각도나 배경을 원하시나요?')
    assert requests_destination_review('지금 청운관 정문이 맞는지 확인해 주실 수 있나요?', '청운관')
    assert not requests_destination_review('청운관에서 사진을 찍어볼까요?', '청운관')
    assert reply_issue('네, 백경이 방금 도착했어요!', 'status', {})
    assert reply_issue('아직 사진은 없어요. 이동 중이니까요.', 'status', {})
    assert reply_issue('이동 중에도 사진 촬영을 준비해 두었으니, 도착하면 찍어드릴게요.', 'photograph', {})
    assert reply_issue('도착점이 맞으시니 바로 출발하고 찍어볼까요?', 'photograph', {})
    assert not reply_issue('도착점이 맞는지 확인해 주실래요?', 'photograph', {})


def test_mixed_language_check_preserves_bilingual_names_and_quotes():
    assert mixed_script_token('사람들给你们에게 알려줄게요.')
    assert not mixed_script_token('서울(首爾)이라는 이름이에요.')
    assert not mixed_script_token('“사람들给你们에게”라고 쓰셨네요.')


def test_generation_notice_is_neither_a_final_answer_nor_a_streamed_answer():
    from campus_mission.ai import AI
    notice = '죄송하지만 답변을 생성하지 못했습니다.'
    assert reply_issue(notice, 'chat', {})
    assert not reply_issue('화면에 “답변을 생성하지 못했습니다”가 나왔나요?', 'chat', {})
    ai = AI()
    shown = []
    ai.partial_reply = shown.append
    ai._draft_reply('{"intent":"chat","target":"","reply":"' + notice, {})
    assert shown == []
