"""Argument validation preserves the model's semantic decision and wording."""
from copy import deepcopy
from types import SimpleNamespace

import pytest

from campus_mission.intent_grounding import validate_model_intent


PLACES = [SimpleNamespace(id='nuri', category='landmark'),
          SimpleNamespace(id='parking_nuri', category='parking')]


def proposal(task='chat', **fields):
    return dict(task=task, place_id='', category='', nearest=False,
                question='', reply='백경이가 직접 만든 답변이에요! 🐳', **fields)


@pytest.mark.parametrize('task', ['chat', 'clarify', 'status', 'cancel', 'analyze_last',
                                  'search', 'locate', 'confirm_destination', 'approve_drive',
                                  'revise_plan', 'correct_origin'])
def test_validation_never_reinterprets_task_or_rewrites_reply(task):
    value = proposal(task)
    original = deepcopy(value)
    result = validate_model_intent(value, '누리관으로 가지 말라는 말을 인용했어요', PLACES)
    assert result['task'] == task
    assert result['reply'] == original['reply']
    assert value == original


@pytest.mark.parametrize('task', ['navigate', 'photograph', 'inspect'])
def test_physical_validation_preserves_model_objective_and_specific_target(task):
    value = {**proposal(task), 'place_id': 'parking_nuri', 'question': '누리관 옆 주차장 통로만 확인'}
    result = validate_model_intent(value, '생략된 후속 표현', PLACES)
    assert result == value


@pytest.mark.parametrize('target', ['', 'not_in_catalog'])
def test_physical_target_must_exist(target):
    with pytest.raises(ValueError, match='valid target'):
        validate_model_intent({**proposal('navigate'), 'place_id': target}, '이동해줘', PLACES)


def test_nearest_requires_an_available_category_and_no_fixed_target():
    value = {**proposal('inspect'), 'nearest': True, 'category': 'parking', 'place_id': 'nuri'}
    result = validate_model_intent(value, '가장 가까운 주차장 통로 확인', PLACES)
    assert result['place_id'] == '' and result['category'] == 'parking'
    assert result['task'] == value['task'] and result['reply'] == value['reply']
    with pytest.raises(ValueError, match='no map candidates'):
        validate_model_intent({**value, 'category': 'elevator'}, '가까운 곳', PLACES)


@pytest.mark.parametrize('selection', [None, 0, 9, True, '2'])
def test_candidate_number_must_be_an_integer_in_protocol_range(selection):
    with pytest.raises(ValueError, match='candidate number'):
        validate_model_intent({**proposal('select_candidate'), 'selection': selection}, '이 후보', PLACES)


def test_valid_selection_is_preserved_and_unrelated_selection_is_removed():
    value = {**proposal('select_candidate'), 'selection': 2}
    assert validate_model_intent(value, '두 번째요', PLACES)['selection'] == 2
    result = validate_model_intent({**proposal('chat'), 'selection': 2}, '고마워요', PLACES)
    assert 'selection' not in result
    assert result['task'] == 'chat' and result['reply'] == proposal()['reply']


def test_model_cannot_display_one_named_destination_and_return_another_marker():
    places=[SimpleNamespace(id='nuri',name='누리관',aliases=[]),SimpleNamespace(id='ch',name='청운관',aliases=[])]
    answer={**proposal('navigate'),'place_id':'ch','reply':'누리관 정문으로 갈까요?'}
    with pytest.raises(ValueError, match='누리관'):
        validate_model_intent(answer,'아니, 누리관 정문으로 바꿔줘.',places)
    assert validate_model_intent({**answer,'place_id':'nuri'},'누리관 정문으로 바꿔줘',places)['place_id']=='nuri'


@pytest.mark.parametrize('task',['correct_origin','revise_plan'])
@pytest.mark.parametrize('target,objective',[('nuri',''),('','다른 위치에서 촬영'),('nuri','누리관 촬영')])
def test_control_cannot_silently_drop_destination_or_action_arguments(task,target,objective):
    value={**proposal(task),'place_id':target,'question':objective}
    with pytest.raises(ValueError,match='인자를 지정할 수 없습니다'):
        validate_model_intent(value,'위치가 달라요',PLACES)
