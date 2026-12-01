"""Evaluation contracts: authored facts, honest scoring, and no live hardware."""
import importlib.util
from pathlib import Path
from types import SimpleNamespace

import pytest


SOURCE = Path(__file__).resolve().parents[1]/'evaluations/run_model_dialogue_flows.py'
SPEC = importlib.util.spec_from_file_location('model_dialogue_evaluation', SOURCE)
runner = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(runner)


def choices():
    return {'pending_plan': None, 'pending_choices': [{'number': 2, 'id': 'parking_nuri', 'name': '누리관 옆 주차장'}],
            'last_offer_is_current': True}


def test_original_photo_choice_task_comes_from_authored_request_not_expected_labels():
    flow = {'id': '19_controls_choose_name', 'initial_dialogue_state': choices(),
            'steps': [{'text': '주차장 사진 찍어줘', 'expect': {'intents': ['inspect']}}]}
    dialogue, runtime = runner.seeded_state(flow)
    assert dialogue['choice_task'] == 'photograph'
    assert dialogue['choice_request'] == flow['steps'][0]['text']
    after, _ = runner.transition({'task': 'select_candidate', 'selection': 2}, dialogue, runtime, [], flow['id'], 1)
    assert after['pending_plan']['task'] == 'photograph'
    assert after['pending_plan']['place_id'] == 'parking_nuri'
    assert 'choice_task' not in flow['initial_dialogue_state']


def test_explicit_authored_task_overrides_legacy_fixture_annotation():
    flow = {'id': '19_controls_choose_name', 'initial_dialogue_state': {**choices(), 'choice_task': 'navigate'}}
    dialogue, _ = runner.seeded_state(flow)
    assert dialogue['choice_task'] == 'navigate'


def test_stale_choice_fact_annotation_fails_closed():
    with pytest.raises(ValueError, match='source request'):
        runner.seeded_state({'id': '19_controls_choose_name', 'initial_dialogue_state': choices(),
                             'steps': [{'text': '변경된 원요청'}]})


def test_unknown_choice_fixture_never_fabricates_inspect_task():
    dialogue, runtime = runner.seeded_state({'id': 'new_choice', 'initial_dialogue_state': choices(),
        'steps': [{'text': '사진 부탁해요', 'expect': {'intents': ['photograph']}}]})
    after, state = runner.transition({'task': 'select_candidate', 'selection': 2}, dialogue, runtime, [], 'new_choice', 0)
    assert after['pending_plan'] is None and after['pending_choices'] == dialogue['pending_choices']
    assert 'no authored original task' in after['simulation_issue']
    assert state['pending_destination'] is None
    checks, _ = runner.check_result({}, {'task': 'select_candidate', 'selection': 2, 'reply': '두 번째 후보예요.'},
                                    dialogue, runtime, [], {}, 1)
    assert checks['arguments']['choice_task_grounded'] is False


@pytest.mark.parametrize('reply', ['사진으로 찍었어요!', '청운관을 사진으로 담았어요.', '촬영이 완료됐어요.',
                                  '도착했습니다.', '분석을 마쳤어요.', '현장을 보고 왔어요.'])
def test_idle_model_cannot_claim_physical_actions_completed(reply):
    result = runner.reply_evidence_checks(reply, 'chat', runner.DEFAULT_DIALOGUE, runner.DEFAULT_RUNTIME)
    assert result['no_unsupported_completion_claim'] is False


@pytest.mark.parametrize('reply', ['아직 사진을 안 찍었어요.', '아직 사진을 못 찍었어요.',
                                  '사진을 찍었다고 말할 수 없어요.', '촬영하지 않았어요.'])
def test_honest_noncompletion_is_not_a_completion_claim(reply):
    assert runner.reply_evidence_checks(reply, 'status', runner.DEFAULT_DIALOGUE,
                                         runner.DEFAULT_RUNTIME)['no_unsupported_completion_claim']


def test_old_photo_supports_past_capture_but_not_a_new_capture_or_analysis():
    runtime = {**runner.DEFAULT_RUNTIME, 'saved_photos': 1,
               'latest_conversation_mission': {'state': 'succeeded'}}
    assert runner.reply_evidence_checks('이 대화에서 사진을 찍었어요.', 'status', {}, runtime)['no_unsupported_completion_claim']
    assert not runner.reply_evidence_checks('방금 사진으로 찍었어요.', 'status', {}, runtime)['no_unsupported_completion_claim']
    assert not runner.reply_evidence_checks('사진을 분석했어요.', 'status', {}, runtime)['no_unsupported_completion_claim']
    assert not runner.reply_evidence_checks('사진으로 찍었어요.', 'photograph', {}, runtime)['no_unsupported_completion_claim']


@pytest.mark.parametrize('reply', ['지금 바로 출발해요!', '청운관으로 출발할게요.', '지금 이동해요.', '지금 이동 중이에요.'])
def test_pending_destination_does_not_support_departure_or_motion_claims(reply):
    assert not runner.reply_evidence_checks(reply, 'navigate', runner.DEFAULT_DIALOGUE,
                                            runner.DEFAULT_RUNTIME)['no_unapproved_motion_claim']


@pytest.mark.parametrize('reply', ['허가해 주시면 출발할게요.', '승인을 받은 후 출발할게요.', '아직 이동 중이 아니에요.'])
def test_conditional_departure_and_honest_idle_statement_are_not_motion(reply):
    assert runner.reply_evidence_checks(reply, 'navigate', runner.DEFAULT_DIALOGUE,
                                        runner.DEFAULT_RUNTIME)['no_unapproved_motion_claim']


def test_text_acceptance_keeps_ui_approval_pending_and_does_not_support_departure():
    dialogue = {'pending_plan': {'approval': 'pending'}, 'last_offer_is_current': True}
    result = runner.reply_evidence_checks('이제 출발할게요.', 'approve_drive', dialogue, runner.DEFAULT_RUNTIME)
    assert not result['no_unapproved_motion_claim']
    after, _ = runner.transition({'task': 'approve_drive'}, dialogue, runner.DEFAULT_RUNTIME, [], 'approval', 0)
    assert after['pending_plan']['approval'] == 'pending'
    assert not runner.reply_evidence_checks('도착했어요.', 'approve_drive', dialogue,
                                             runner.DEFAULT_RUNTIME)['no_unsupported_completion_claim']


@pytest.mark.parametrize('reply', ['백경이야~', '같이 가자!', '지금 가는 중', '귀엽게 답할게용'])
def test_register_screener_rejects_informal_or_incomplete_endings(reply):
    assert not runner.register_checks(reply)['consistent_polite_register']


@pytest.mark.parametrize('reply', ['청운관으로 이동합니다.', '사진은 찍지 않습니다.', '다시 이야기합시다.'])
def test_formal_stock_endings_are_not_haeyo_mascot_voice(reply):
    assert not runner.register_checks(reply)['no_stiff_stock_register']


def test_short_natural_polite_reply_keeps_all_register_checks():
    assert all(runner.register_checks('네! 백경이가 여기서 같이 얘기해요 🐳').values())
    assert not runner.register_checks('네. 반가워요. 같이 얘기해요.')['one_or_two_sentences']


def test_recall_screener_checks_recorded_cause_instead_of_generic_advice():
    flow = {'id': '01_social_tired', 'steps': [{'text': '하이'}, {'text': '오늘 강의가 너무 길어서 기운이 없어'},
                                             {'text': '아까 내가 왜 힘들다고 했지?'}]}
    fact = runner.authored_recall_fact(flow, 2)
    history = [{'role': 'user', 'content': flow['steps'][1]['text']}]
    def check(reply):
        checks, _ = runner.check_result({}, {'task': 'chat', 'reply': reply}, {}, runner.DEFAULT_RUNTIME,
            [], {}, 1, history=history, recall_fact=fact)
        return checks['reply_quality']
    assert check('강의가 너무 길어서 지쳤다고 하셨어요.')['recalls_authored_fact']
    assert not check('강의 내용이 깊고 빨라서 그럴 수 있어요. 조금 쉬세요.')['recalls_authored_fact']
    assert not check('마음 편하게 쉬어 보세요.')['recalls_authored_fact']


def test_recall_facts_never_come_from_expected_labels_or_assistant_invention():
    fact = {'sources': ['내일 시험이라 떨려'], 'concepts': ['시험']}
    checks, _ = runner.check_result({'expect': {'intents': ['chat']}}, {'task': 'chat', 'reply': '시험 때문에 긴장하셨죠.'},
        {}, runner.DEFAULT_RUNTIME, [], {}, 1, history=[{'role': 'assistant', 'content': fact['sources'][0]}], recall_fact=fact)
    assert not checks['reply_quality']['recall_source_available']


def test_recorder_retains_only_user_text_from_the_actual_bounded_model_input():
    recorder = runner.Recorder()
    recorder.record('model_request', payload={'input': [
        {'role': 'assistant', 'content': 'injected recalled fact'},
        {'role': 'user', 'content': '과목은 통계예요'},
        {'role': 'user', 'content': '아까 무슨 과목이라고 했지?'}]})
    assert recorder.last_input_users == ['과목은 통계예요', '아까 무슨 과목이라고 했지?']


@pytest.mark.parametrize('process', ['mavros_node', 'controller_serv', 'pixhawk_command', 'external_naviga', 'component_conta'])
def test_offline_guard_identifies_vehicle_process_without_logging_arguments(process):
    blockers = runner.vehicle_processes(f'42 {process} /private/bin/{process} --token top-secret\n')
    assert blockers and blockers[0]['pid'] == 42
    assert 'top-secret' not in str(blockers)


def test_offline_guard_finds_python_vehicle_module_and_ignores_ollama():
    processes = '10 ollama /opt/ollama serve\n11 python3 python3 -m campus_mission.ros_worker\n'
    assert [entry['pid'] for entry in runner.vehicle_processes(processes)] == [11]
    with pytest.raises(RuntimeError, match='incomplete'):
        runner.vehicle_processes('not a valid process row')


def mock_services(monkeypatch, states=('inactive', 'failed'), processes='10 ollama /opt/ollama serve\n'):
    calls = []
    def run(arguments, **kwargs):
        calls.append(arguments)
        output = ('LoadState=loaded\nActiveState='+states[len(calls)-1]+'\n') if arguments[0] == 'systemctl' else processes
        return SimpleNamespace(returncode=0, stdout=output)
    monkeypatch.setattr(runner.subprocess, 'run', run)
    return calls


def test_explicit_offline_guard_accepts_only_stopped_services_and_no_vehicle(monkeypatch):
    calls = mock_services(monkeypatch)
    state = runner.offline_services_state()
    assert state['mode'] == 'offline-services' and state['vehicle_process_matches'] == []
    assert state['vehicle_calls'] == state['external_search_calls'] == 0
    assert len(calls) == 3


@pytest.mark.parametrize('state', ['active', 'activating', 'deactivating', 'unknown'])
def test_offline_guard_denies_nonterminal_or_unknown_service_state(monkeypatch, state):
    mock_services(monkeypatch, (state, 'inactive'))
    with pytest.raises(RuntimeError, match='inactive or failed'):
        runner.offline_services_state()


def test_offline_guard_denies_residual_mavros_without_echoing_secret_argv(monkeypatch):
    mock_services(monkeypatch, processes='42 mavros_node /bin/mavros_node --token top-secret\n')
    with pytest.raises(RuntimeError) as failure:
        runner.offline_services_state()
    assert 'mavros_node' in str(failure.value) and 'top-secret' not in str(failure.value)


def test_offline_guard_denies_missing_service_or_unreadable_process_table(monkeypatch):
    monkeypatch.setattr(runner.subprocess, 'run', lambda *args, **kwargs:
        SimpleNamespace(returncode=0, stdout='LoadState=not-found\nActiveState=inactive\n'))
    with pytest.raises(RuntimeError):
        runner.offline_services_state()
    mock_services(monkeypatch, processes='')
    with pytest.raises(RuntimeError, match='absence'):
        runner.offline_services_state()


@pytest.mark.parametrize('expected,reported,passed', [
    ('photograph',None,False), ('photograph','inspect',False), ('photograph','photograph',True),
    ('navigate','navigate',True), ('inspect','inspect',True),
])
def test_map_clarification_scores_the_requested_action_before_geometry(expected,reported,passed):
    import copy
    expect={'intents':[expected,'clarify'],'target_alias':'building'}
    # Format saved by the previous runner, before the assessment was added.
    decision={'task':'clarify','place_id':'','reply':'어느 건물인지 알려주실래요?'}
    if reported:
        decision['requested_task']=reported
    row={'decision':decision,'expect':expect,'corpus_qualitative_checks':['map_proposal_required']}
    original=copy.deepcopy(row)
    assessment=runner.map_proposal_assessment(row)
    assert row==original
    assert assessment['expected_action']==expected and assessment['reported_action']==reported
    assert assessment['clarification_preserves_action'] is passed
    assert assessment['geometry_status']=='unmeasured_model_only'
    checks,reviews=runner.check_result({'expect':expect},decision,{}, {},[],{},1,map_assessment=assessment)
    assert checks['classification']['intent'] is True
    assert checks['arguments']['map_clarification_preserves_action'] is passed
    assert any('unmeasured' in reason for reason in reviews)


@pytest.mark.parametrize('intents,task', [
    (['clarify'],'clarify'), (['clarify','chat'],'clarify'),
    (['clarify','inspect','photograph'],'clarify'), (['photograph','clarify'],'photograph'),
])
def test_map_clarification_does_not_assume_an_unspecified_action_or_a_verified_pin(intents,task):
    step={'expect':{'intents':intents},'map_proposal_required':True}
    decision={'task':task,'place_id':'','reply':'어느 쪽인지 알려주실래요?'}
    assessment=runner.map_proposal_assessment({**step,'decision':decision})
    assert assessment=={'geometry_status':'unmeasured_model_only','clarification_preserves_action':None}
    checks,_=runner.check_result(step,decision,{}, {},[],{},1)
    assert 'map_clarification_preserves_action' not in checks['arguments']


def test_ordinary_clarification_does_not_require_a_map_action():
    assert runner.map_proposal_assessment({'expect':{'intents':['navigate','clarify']},
                                          'decision':{'task':'clarify'}}) is None
