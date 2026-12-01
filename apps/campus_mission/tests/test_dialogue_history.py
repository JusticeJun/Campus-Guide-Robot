from campus_mission.dialogue_history import recent_messages


def message(role, text):
    return {'role': role, 'content': text}


def test_plan_correction_survives_verbose_review_in_small_context():
    old = [message('user', '파라다이스카페에 가줘'), message('assistant', '카페로 갈까요?')]
    correction = message('user', '카페 말고 누리관에서 사진만 찍어줘')
    review = message('assistant', '누리관 촬영 계획입니다. ' * 50)
    follow_up = [message('user', '두 장만'), message('assistant', '두 장으로 수정했어요.')]
    history = old + [correction, review] + follow_up
    assert recent_messages(history, 50, lambda m: len(m['content'])) == [correction, *follow_up]
    assert recent_messages(history, 5000, lambda m: len(m['content'])) == history


def test_short_answer_cannot_outlive_its_request():
    history = [message('user', '웅비관에서 사진만 찍어줘'), message('assistant', '네')]
    assert recent_messages(history, 2, lambda m: len(m['content'])) == []
    assert recent_messages(history, 100, lambda m: len(m['content']), limit=1) == history[:1]
