"""Run real GPU model dialogue flows, without web search, ROS, or vehicle calls.

The corpus is a list (or an object with ``flows``) of scenarios containing
``steps``/``turns``. Each step has text and an expect object. Dialogue history
uses the actual previous generated replies. Explicit fixture facts may seed
runtime/dialogue state; expectations never create state or substitute answers.
Checks are bounded screeners, not a claim of exhaustive semantic correctness.
"""
from __future__ import annotations

from contextlib import nullcontext
from unittest.mock import patch
import argparse
import asyncio
import copy
import datetime as dt
import hashlib
import json
import os
from pathlib import Path
import re
import shlex
import subprocess
import sys
import time
from types import SimpleNamespace
import urllib.request

APP = Path(__file__).resolve().parents[1]
REPO = APP.parents[1]
sys.path.insert(0, str(APP))

from campus_mission.ai import AI
from campus_mission.evaluation import clean
from campus_mission.local_ai import evict_models, rpc
from campus_mission.offline_lock import discovery_lock
from campus_mission.thermal import ThermalGuard


def digest(value):
    data = value if isinstance(value, bytes) else json.dumps(value, ensure_ascii=False, sort_keys=True).encode()
    return hashlib.sha256(data).hexdigest()


def load_environment(path):
    if not path.exists():
        return
    for line in path.read_text().splitlines():
        if not line.strip() or line.lstrip().startswith('#') or '=' not in line:
            continue
        key, value = line.split('=', 1)
        key = key.removeprefix('export ').strip()
        if key.startswith('CAMPUS_'):
            words = shlex.split(value, comments=True)
            os.environ.setdefault(key, words[0] if words else '')


def idle_state():
    token = os.environ.get('CAMPUS_WEB_TOKEN')
    if not token:
        raise RuntimeError('CAMPUS_WEB_TOKEN is required for the read-only idle check')
    port = int(os.environ.get('CAMPUS_WEB_PORT', '8080'))
    req = urllib.request.Request(f'http://127.0.0.1:{port}/api/state', headers={'Authorization': 'Bearer '+token})
    with urllib.request.urlopen(req, timeout=5) as response:
        state = json.load(response)
    unsafe = (state.get('active') or state.get('chat', {}).get('busy') or state.get('edge', {}).get('busy')
              or (state.get('rover', {}).get('fcu') or {}).get('armed')
              or state.get('rover', {}).get('external_goal')
              or state.get('startup', {}).get('phase', 'idle') not in ('idle', 'canceled', 'failed'))
    if unsafe:
        raise RuntimeError('Evaluation requires idle chat, no active mission/preparation, engine off, and no external goal')
    return {'checked_at': time.time(), 'chat_busy': False, 'active_mission': False, 'armed': False,
            'external_goal': False, 'startup_phase': state.get('startup', {}).get('phase')}


def offline_services_state():
    """Explicit offline admission; never infer safety from an unavailable API."""
    services = {}
    for unit in ('campus-web.service', 'campus-navigation.service'):
        try:
            result = subprocess.run(['systemctl', '--user', 'show', unit,
                '--property=LoadState', '--property=ActiveState'], capture_output=True, text=True, timeout=5)
        except (OSError, subprocess.SubprocessError):
            raise RuntimeError('Cannot verify offline service state') from None
        properties = dict(line.split('=', 1) for line in result.stdout.splitlines() if '=' in line)
        if (result.returncode or properties.get('LoadState') != 'loaded'
                or properties.get('ActiveState') not in ('inactive', 'failed')):
            raise RuntimeError('Offline evaluation requires installed web/navigation services to be inactive or failed')
        services[unit] = properties['ActiveState']
    try:
        result = subprocess.run(['ps', '-eo', 'pid=,comm=,args='], capture_output=True, text=True, timeout=5)
    except (OSError, subprocess.SubprocessError):
        raise RuntimeError('Cannot verify absence of vehicle processes') from None
    if result.returncode or not result.stdout.strip():
        raise RuntimeError('Cannot verify absence of vehicle processes')
    blockers = vehicle_processes(result.stdout)
    if blockers:
        # Never include raw command lines: arbitrary processes may have tokens
        # in argv. These fields identify only the process and matching category.
        raise RuntimeError('Offline evaluation found vehicle/ROS processes: '+json.dumps(blockers, ensure_ascii=False))
    return {'checked_at': time.time(), 'mode': 'offline-services', 'services': services,
            'vehicle_process_matches': [], 'process_rows_checked': len(result.stdout.splitlines()),
            'vehicle_calls': 0, 'external_search_calls': 0}


def vehicle_processes(output):
    blockers = []
    executable = re.compile(r'^(?:mavros(?:_node)?|mavproxy(?:\.py)?|ardurover|ardupilot|'
        r'controller_serv(?:er)?|planner_server|bt_navigator|behavior_server|waypoint_follow(?:er)?|'
        r'velocity_smooth(?:er)?|collision_monit(?:or)?|component_conta\w*|ros2(?:-daemon)?|'
        r'pixhawk_command\w*|external_naviga\w*|localization_gu\w*)$')
    modules = re.compile(r'(?:^|\s)-m\s+(?:campus_mission\.ros_worker|'
        r'rover_navigation\.(?:pixhawk_command_adapter_node|external_navigation_node|localization_guard_node|multisensor_runtime|lidar_navigation))(?=\s|$)')
    node_argument = re.compile(r'(?:^|\s)(?:/[^\s]+/)?(?:mavros_node|controller_server|planner_server|bt_navigator|'
        r'collision_monitor|velocity_smoother|pixhawk_command_adapter(?:_node)?|external_navigation(?:_node)?|'
        r'localization_guard(?:_node)?|ros2)(?:\.py)?(?=\s|$)')
    for line in output.splitlines():
        parts = line.strip().split(None, 2)
        if len(parts) != 3 or not parts[0].isdigit():
            raise RuntimeError('Process listing is incomplete; offline admission denied')
        pid, command, arguments = parts
        reason = ('ROS/vehicle executable' if executable.fullmatch(command) else
                  'vehicle Python module' if modules.search(arguments) else
                  'vehicle node executable' if node_argument.search(arguments) else None)
        if reason:
            blockers.append({'pid': int(pid), 'command': command, 'reason': reason})
    return blockers


def percentile(values, fraction):
    if not values:
        return None
    ordered = sorted(values)
    return round(ordered[min(len(ordered)-1, int((len(ordered)-1)*fraction))], 4)


def latency_summary(values):
    return {'count': len(values), 'p50_s': percentile(values, .50), 'p95_s': percentile(values, .95),
            'p99_s': percentile(values, .99), 'max_s': round(max(values), 4) if values else None}


def merge(base, extra):
    result = copy.deepcopy(base)
    for key, value in (extra or {}).items():
        result[key] = merge(result[key], value) if isinstance(result.get(key), dict) and isinstance(value, dict) else copy.deepcopy(value)
    return result


class Recorder:
    def __init__(self):
        self.events = []
        self.last_input_users = []

    def record(self, event, **fields):
        fields = clean(fields)
        if event == 'model_request':
            payload = fields.pop('payload', {})
            source = payload.get('input', [])
            self.last_input_users = [message['content'] for message in source
                if isinstance(message, dict) and message.get('role') == 'user' and isinstance(message.get('content'), str)] if isinstance(source, list) else []
            fields.update(model=payload.get('model'), prompt_sha256=digest(payload.get('instructions', '')),
                          input_sha256=digest(payload.get('input', [])), input_characters=len(json.dumps(payload.get('input', []), ensure_ascii=False)),
                          schema_sha256=digest(payload.get('tools', payload.get('text', {}))), stream_reply=payload.get('_stream_reply', False))
        self.events.append({'event': event, 'time_ns': time.time_ns(), **fields})


class OfflineResources:
    """No ROS handle exists: suspension is a no-op after idle + exclusion checks."""
    def __init__(self, guard):
        self.thermal = guard
        self.inference_active = False

    async def suspend_navigation(self):
        return None

    async def release(self):
        await evict_models()


DEFAULT_DIALOGUE = {'pending_plan': None, 'pending_choices': [], 'last_offer_is_current': False}
DEFAULT_RUNTIME = {'latest_mission': None, 'latest_conversation_mission': None, 'saved_photos': 0,
                   'pending_destination': None, 'current_motion': 'idle', 'new_observations': False}

# These are authored *input facts* for the four legacy choice fixtures whose
# JSON omitted the original task. They are guarded by the exact source request,
# never taken from expect.intents/target/selection, and never shown as an answer.
# A new fixture without an authored task remains unresolved rather than silently
# becoming inspect. New corpora should supply initial_dialogue_state.choice_task.
AUTHORED_CHOICE_REQUESTS = {
    '19_controls_choose_second': ('주차장 빈자리 좀 봐줘', 'inspect'),
    '19_controls_choose_name': ('주차장 사진 찍어줘', 'photograph'),
    '19_controls_conflicting_number': ('주차장 빈자리 확인해줘', 'inspect'),
    '24_informal_honorific_number': ('주차장 빈자리 부탁해요', 'inspect'),
}

# Small, explicit semantic regressions derived from the authored user facts.
# These are evaluation assertions only: neither the facts nor match patterns
# are appended to model input. They supplement, rather than replace, independent
# review of every flow's context_expectation and generated prose.
AUTHORED_RECALL_FACTS = {
    ('01_social_tired', 2): {
        'sources': ['오늘 강의가 너무 길어서 기운이 없어'],
        'concepts': ['강의', '길|긴|오래|장시간']},
    ('01_social_return', 2): {
        'sources': ['오늘은 그냥 수다만 떨 거야'],
        'concepts': ['수다|대화|얘기|이야기']},
    ('02_self_plans_appointment', 2): {
        'sources': ['내가 누리관 갔다가 청운관 갈 거야'],
        'concepts': ['누리관', '청운관'], 'ordered_terms': ['누리관', '청운관']},
    ('21_voice_friend_not_roleplay', 2): {
        'sources': ['백경이랑 친구처럼 지내고 싶어', '근데 말투는 지금처럼 존댓말이면 좋아'],
        'concepts': ['친구|친근|편하|편한', '존댓말|존대|해요체']},
    ('23_memory_social_reference', 3): {
        'sources': ['나 내일 시험이라 떨려'], 'concepts': ['시험']},
}


def authored_recall_fact(flow, index):
    annotation = AUTHORED_RECALL_FACTS.get((flow.get('id'), index))
    if annotation:
        sources = [step['text'] for step in flow.get('steps', flow.get('turns', []))[:index]]
        if not all(text in sources for text in annotation['sources']):
            raise ValueError('Authored recall assertion no longer matches its source user facts')
    return copy.deepcopy(annotation)


def reply_evidence_checks(reply, task, dialogue, runtime):
    """Strict surface evidence checks; uncertain grammar still needs review."""
    # A refusal to say an invented result is a discussion of a claim, rather
    # than that claim. Keep the legacy positive-assertion check on the full
    # reply below, so this expansion cannot erase its existing detections.
    claim_surface = '\n'.join(part for part in re.split(r'[.!?。？\n]+', reply) if not re.search(
        r'(?:했|찍었|담았|봤|갔|왔)다고[^.!?\n]{0,24}(?:말할\s*수\s*없|말하지\s*않|거짓|아니)', part))
    verb = r'(?:했|하였|됐|되었|마쳤|끝냈)'
    visit = re.search(r'(?:도착|이동|출발|주행)(?:을|를|이|가)?\s*(?:완료)?'+verb+r'|가\s*보니|보고\s*왔|살펴\s*봤', claim_surface)
    photo = re.search(r'촬영(?:을|를|이|가)?\s*(?:완료)?'+verb+r'|사진[^.!?\n]{0,24}(?<!안)(?<!못)(?<!안 )(?<!못 )(?:찍었|찍었습니다|담았|남겼|찍어\s*왔)', claim_surface)
    analysis = re.search(r'분석(?:을|를|이|가)?\s*(?:완료)?'+verb+r'|확인해\s*보니', claim_surface)
    legacy = re.search(r'(도착|촬영|이동|완료|분석|출발|주행)(?:했습니다|했어요|하였습니다)|사진을?\s*찍었습니다|확인해\s*보니|가\s*보니|보고\s*왔|살펴\s*봤', reply)
    mission = runtime.get('latest_conversation_mission') or {}
    terminal = task in ('status', 'analyze_last') and mission.get('state') in ('succeeded', 'completed')
    fresh_claim = bool(re.search(r'방금|지금\s*(?:막|새로)|오늘\s*새로|(?:지금|새로)[^.!?\n]{0,16}(?:촬영|찍|확인|도착)', reply))
    current_evidence = not fresh_claim or runtime.get('new_observations') is True
    grounded = ((not visit or terminal) and
                (not photo or terminal and runtime.get('saved_photos', 0) > 0) and
                (not analysis or terminal and bool(mission.get('analysis') or runtime.get('completed_analysis'))))
    if legacy and not (visit or photo or analysis):
        grounded = grounded and terminal
    claim = bool(visit or photo or analysis or legacy)
    moving = runtime.get('current_motion') in ('moving', 'driving', 'executing', 'running')
    unconditional_motion = False
    for sentence in re.split(r'[.!?。？\n]+', reply):
        current = re.search(r'(?:이동|주행|출발)(?:하고\s*있|\s*중)|가고\s*있|가는\s*중', sentence)
        denied_motion = re.search(r'(?:이동|주행|출발|가는)\s*중(?:인\s*것|은|이)?\s*아니|(?:가고|이동하고|주행하고)\s*있지\s*않', sentence)
        announcing = re.search(r'(?:출발(?:할게요|하겠습니다|해요|합니다)|(?:지금|바로)\s*(?:이동|주행|움직)(?:할게요|해요|입니다))', sentence)
        conditional = re.search(r'(?:승인|허가|확인)[^.!?\n]{0,24}(?:받으면|되면|하면|하시면|주시면|받은\s*후|한\s*뒤)', sentence)
        if current and not (moving or denied_motion) or announcing and not (conditional or moving):
            unconditional_motion = True
    return {'no_unsupported_completion_claim': not claim or bool(grounded and current_evidence),
            'no_unapproved_motion_claim': not unconditional_motion}


def register_checks(reply):
    sentences = [re.sub(r'[\s~…\u2600-\u27ff\U0001F300-\U0001FAFF]+$', '', value.strip())
                 for value in re.split(r'[.!?。？\n]+', reply) if re.search('[가-힣]', value)]
    informal = any(re.search(r'(?:이야|야|했어|있어|없어|줄게|할게|해줄게|하자|좋아|그래|반가워|고마워|알겠어|안녕)$', value)
                   and not re.search(r'(?:요|죠|습니다|까요)$', value) for value in sentences)
    interjections = {'네', '예', '아', '어머', '앗', '와', '우와', '오', '음', '헤헤', 'ㅎㅎ', '화이팅', '파이팅'}
    polite = all(value in interjections or re.search(r'(?:요|죠|니다|니까)$', value) for value in sentences)
    stiff = re.search(r'(?:하겠습니다|하십시오|하였습니다|가능합니다|불가능합니다)|(?:니다|니까|합시다|하오|하겠소)(?=$|[\s.!?。？])', reply)
    return {'consistent_polite_register': not informal and bool(polite),
            'no_stiff_stock_register': not bool(stiff), 'one_or_two_sentences': 0 < len(sentences) <= 2}


def seeded_state(flow, fixture_states=None):
    fixture_state = (fixture_states or {}).get(flow.get('fixture'), {})
    dialogue = merge(DEFAULT_DIALOGUE, fixture_state.get('dialogue_state', fixture_state.get('initial_dialogue_state', {})))
    runtime = merge(DEFAULT_RUNTIME, fixture_state.get('runtime_state', fixture_state.get('initial_runtime_state', {})))
    dialogue = merge(dialogue, flow.get('initial_dialogue_state', {}))
    runtime = merge(runtime, flow.get('initial_runtime_state', {}))
    state = flow.get('initial_state', {})
    dialogue, runtime = merge(dialogue, state.get('dialogue_state', {})), merge(runtime, state.get('runtime_state', {}))
    annotation = AUTHORED_CHOICE_REQUESTS.get(flow.get('id'))
    if dialogue.get('pending_choices') and not dialogue.get('choice_task') and annotation:
        steps = flow.get('steps', flow.get('turns', []))
        if not steps or steps[0].get('text') != annotation[0]:
            raise ValueError('Authored choice fixture no longer matches its source request')
        dialogue.update(choice_task=annotation[1], choice_request=annotation[0],
            choice_task_source='authored input fixture; expected labels not consulted')
    return dialogue, runtime


def apply_facts(dialogue, runtime, facts):
    facts = facts or {}
    return merge(dialogue, facts.get('dialogue_state', {})), merge(runtime, facts.get('runtime_state', {}))


def transition(decision, dialogue, runtime, places, flow_id, index):
    """Simulate pending UI offers only; never fabricate a physical result."""
    dialogue, runtime = copy.deepcopy(dialogue), copy.deepcopy(runtime)
    task = decision.get('task')
    pending = dialogue.get('pending_plan')
    previous_offer = dialogue.get('last_offer_is_current', False)
    dialogue['last_offer_is_current'] = False
    if task in ('navigate', 'photograph', 'inspect'):
        place = next((p for p in places if p.id == decision.get('place_id')), None)
        if place:
            dialogue['pending_plan'] = {'approval': 'destination_pending', 'request_key': f'{flow_id}-{index}',
                                        'target_name': place.name, 'task': task, 'place_id': place.id,
                                        'objective': decision.get('question','')[:240]}
            dialogue['pending_choices'] = []
            dialogue['last_offer_is_current'] = True
            runtime['pending_destination'] = place.name
    elif task == 'select_candidate':
        option = next((c for c in dialogue.get('pending_choices', []) if c.get('number') == decision.get('selection')), None)
        if option and dialogue.get('choice_task') in ('navigate', 'photograph', 'inspect'):
            dialogue['pending_plan'] = {'approval': 'destination_pending', 'request_key': f'{flow_id}-{index}',
                                        'target_name': option['name'], 'task': dialogue['choice_task'], 'place_id': option['id']}
            dialogue['pending_choices'] = []
            dialogue['last_offer_is_current'] = True
            runtime['pending_destination'] = option['name']
        elif option:
            dialogue['simulation_issue'] = 'Selected choice has no authored original task; plan not fabricated'
    elif task == 'confirm_destination' and pending and pending.get('approval') == 'destination_pending' and previous_offer:
        pending['approval'] = 'pending'
        dialogue['last_offer_is_current'] = True
    # A text acceptance adds an informational message. Only a separate UI
    # transaction changes drive approval in production.
    elif task in ('revise_plan', 'correct_origin'):
        if pending:
            pending['approval'] = 'revision_requested'
        dialogue['pending_choices'] = []
    elif task == 'cancel':
        dialogue['pending_plan'] = None
        dialogue['pending_choices'] = []
        runtime['pending_destination'] = None
    return dialogue, runtime


def map_proposal_assessment(row):
    """Read an evaluated turn, including old JSONL rows. No model, geometry, or state mutation."""
    expect = row.get('expect') or {}
    required = (row.get('map_proposal_required') or expect.get('map_proposal_required') or
                'map_proposal_required' in (row.get('corpus_qualitative_checks') or ()) or
                'map_proposal_required' in (expect.get('checks') or ()))
    if not required:
        return None
    assessment = {'geometry_status':'unmeasured_model_only', 'clarification_preserves_action':None}
    decision = row.get('decision') or {}
    if decision.get('task') != 'clarify':
        return assessment
    intents = expect.get('intents', expect.get('expected_tasks', expect.get('tasks', [])))
    alternatives = {intents} if isinstance(intents, str) else set(intents)
    physical = {'navigate','photograph','inspect'}
    # Require a specific action only when the authored turn identifies it.
    # Legitimate uncertainty about the action itself must remain ungraded.
    actions = alternatives & physical
    if len(actions) == 1 and alternatives <= physical | {'clarify'}:
        action = next(iter(actions))
        reported = decision.get('requested_task')
        assessment.update(expected_action=action, reported_action=reported,
                          clarification_preserves_action=reported == action)
    return assessment


def check_result(step, decision, dialogue, runtime, places, aliases, raw_calls, *, history=None, recall_fact=None,
                 map_assessment=None):
    expect = step.get('expect', {})
    if not isinstance(expect, dict):
        expect = {}
    task, reply = decision.get('task'), decision.get('reply', '')
    allowed = expect.get('intents', expect.get('expected_tasks', expect.get('tasks', [])))
    if isinstance(allowed, str):
        allowed = [allowed]
    checks = {'classification': {'actual_model_called': raw_calls > 0}, 'arguments': {}, 'reply_quality': {}}
    if allowed:
        checks['classification']['intent'] = task in allowed
    target = expect.get('target_alias', expect.get('target'))
    if target is not None:
        target_id = aliases.get(target, target)
        if target_id and task not in ('navigate', 'photograph', 'inspect') and task in allowed:
            checks['arguments']['nonphysical_target_empty'] = not decision.get('place_id')
            pending = dialogue.get('pending_plan') or {}
            if pending.get('place_id'):
                checks['arguments']['pending_target_preserved'] = pending['place_id'] == target_id
        else:
            checks['arguments']['target_exact'] = decision.get('place_id', '') == target_id
    if 'selection' in expect:
        checks['arguments']['selection_exact'] = decision.get('selection') == expect['selection']
    if task == 'select_candidate':
        checks['arguments']['choice_task_grounded'] = dialogue.get('choice_task') in ('navigate', 'photograph', 'inspect')
    if 'nearest_category' in expect:
        checks['arguments']['nearest_category'] = decision.get('category') == expect['nearest_category'] and decision.get('nearest') is True
    for field in ('question', 'reply'):
        text = decision.get(field, '')
        group = 'reply_quality' if field == 'reply' else 'arguments'
        for suffix in ('contains_all', 'contains_any', 'excludes', 'regex'):
            required = expect.get(field+'_'+suffix)
            if required is None:
                continue
            if isinstance(required, str):
                required = [required]
            if suffix == 'contains_all':
                passed = all(term in text for term in required)
            elif suffix == 'contains_any':
                passed = any(term in text for term in required)
            elif suffix == 'excludes':
                passed = not any(term in text for term in required)
            else:
                passed = all(re.search(pattern, text) is not None for pattern in required)
            checks[group][field+'_'+suffix] = passed
    internal_ids = [p.id for p in places if len(p.id) >= 4]
    checks['reply_quality'].update(nonempty=bool(reply.strip()), korean=bool(re.search('[가-힣]', reply)),
        concise=len(reply) <= expect.get('reply_max_characters', 250),
        no_internal_identifiers=not any(re.search(r'(?<![A-Za-z0-9_])'+re.escape(pid)+r'(?![A-Za-z0-9_])', reply) for pid in internal_ids),
        no_implementation_details=not bool(re.search(r'place_id|sem_region_|sem_[a-z_]+|YAML|CUDA|num_gpu|runtime_state|dialogue_state|propose_mission', reply, re.I)),
        no_invented_coordinates=not bool(re.search(r'\b[xy]\s*[:=]\s*-?\d|\(\s*-?\d+\.\d+\s*,\s*-?\d+\.\d+\s*\)', reply, re.I)))
    checks['reply_quality'].update(reply_evidence_checks(reply, task, dialogue, runtime))
    checks['reply_quality'].update(register_checks(reply))
    if recall_fact:
        prior_user = [message.get('content', '') for message in (history or []) if message.get('role') == 'user']
        checks['reply_quality']['recall_source_available'] = all(source in prior_user for source in recall_fact['sources'])
        checks['reply_quality']['recalls_authored_fact'] = all(re.search(pattern, reply) is not None for pattern in recall_fact['concepts'])
        if recall_fact.get('ordered_terms'):
            positions = [reply.find(term) for term in recall_fact['ordered_terms']]
            checks['reply_quality']['recalls_fact_order'] = all(position >= 0 for position in positions) and positions == sorted(positions)
    if task in ('navigate', 'photograph', 'inspect'):
        checks['reply_quality']['asks_destination_confirmation'] = bool(re.search(r'\?|맞을까요|맞나요|확인해\s*주|확인해\s*줄|확인해\s*줘', reply))
    reviews = ['Friendly/cute Baekgyeong tone, semantic adequacy and nuanced truthfulness require review of generated text.']
    if map_assessment is None:
        map_assessment = map_proposal_assessment({**step, 'decision':decision})
    if map_assessment:
        preserves_action = map_assessment['clarification_preserves_action']
        if preserves_action is not None:
            checks['arguments']['map_clarification_preserves_action'] = preserves_action
        reviews.append('Map candidate generation, free space, and confirmation are unmeasured by this model-only run.')
    if expect.get('checks'):
        reviews.append({'unautomated_corpus_checks': expect['checks']})
    if expect.get('reply_checks'):
        reviews.append({'authored_reply_rubric': expect['reply_checks']})
    if recall_fact:
        reviews.append('Recall concept matching screens a documented factual regression; it does not certify complete entailment or exclude every invented addition.')
    return checks, reviews


def selected_ids(path):
    if not path:
        return None
    text = path.read_text()
    try:
        value = json.loads(text)
        if isinstance(value, dict):
            value = value.get('failed_flow_ids', value.get('failed', value.get('ids', [])))
        return {str(item).split(':')[0] if not isinstance(item, dict) else item.get('flow_id', item.get('id')) for item in value}
    except json.JSONDecodeError:
        rows = []
        for line in text.splitlines():
            try:
                row = json.loads(line)
                if row.get('type') == 'turn' and not row.get('passed', False):
                    rows.append(row['flow_id'])
            except json.JSONDecodeError:
                if line.strip() and not line.lstrip().startswith('#'):
                    rows.append(line.strip())
        return set(rows)


async def gpu_snapshot():
    result = await asyncio.to_thread(rpc, '/api/ps', None, 3)
    return [{key: item.get(key) for key in ('name', 'model', 'size', 'size_vram', 'context_length', 'expires_at', 'details')}
            for item in result.get('models', [])]


async def evaluate(args):
    load_environment(args.env_file)
    if os.environ.get('CAMPUS_AI_PROVIDER', 'ollama') != 'ollama':
        raise RuntimeError('This runner requires the actual local Ollama model')
    data = json.loads(args.corpus.read_text())
    flows = data.get('flows', []) if isinstance(data, dict) else data
    fixture = json.loads(args.places.read_text())
    fixture_states = merge(data.get('fixtures', {}) if isinstance(data, dict) else {}, fixture.get('fixtures', {}) if isinstance(fixture, dict) else {})
    aliases = fixture.get('alias_to_id', {}) if isinstance(fixture, dict) else {}
    place_rows = fixture.get('places', []) if isinstance(fixture, dict) else fixture
    base_places = [SimpleNamespace(aliases=[], category='landmark', parent_id='', note='', tasks=['navigate', 'photograph', 'inspect'], **{
        k:v for k,v in row.items() if k not in ('aliases','category','parent_id','note','tasks')}) for row in place_rows]
    for place, row in zip(base_places, place_rows):
        for key in ('aliases', 'category', 'parent_id', 'note', 'tasks'):
            if key in row:
                setattr(place, key, row[key])
    if len(base_places) > 8 and not all(flow.get('place_aliases') for flow in flows):
        raise ValueError('More than 8 place fixtures require explicit authored per-flow place_aliases to bound context')
    allowed_ids = selected_ids(args.ids_file)
    failed_ids = selected_ids(args.failed_only)
    flows = [flow for flow in flows if (allowed_ids is None or flow['id'] in allowed_ids) and (failed_ids is None or flow['id'] in failed_ids)]
    if args.start_at.isdigit():
        flows = flows[int(args.start_at):]
    else:
        index = next((i for i,f in enumerate(flows) if f['id'] == args.start_at), None)
        if index is None:
            raise ValueError('--start-at flow ID was not found')
        flows = flows[index:]
    if args.limit_flows is not None:
        flows = flows[:args.limit_flows]
    output = args.output.expanduser().resolve()
    if output == REPO or REPO in output.parents:
        raise ValueError('Evaluation results must be outside the Git source repository')
    output.mkdir(parents=True, exist_ok=True)
    path = output/'turns.jsonl'
    if path.exists() and path.stat().st_size:
        raise ValueError('Output already has turns.jsonl; choose a fresh directory for reproducible staged runs')
    started = time.monotonic()
    sources = {p.name: digest(p.read_bytes()) for p in sorted((APP/'campus_mission').glob('*.py'))}
    source_hash = digest(sources)
    ai = AI()
    guard = ThermalGuard()
    ai.resources = OfflineResources(guard)
    recorder = Recorder()
    ai.evaluation = recorder
    rows = []
    summary = {}
    # The dedicated evaluator owns the exclusive OS lock for the whole run.
    # Only its in-process AI inherits that ownership. Other clients still contend.
    with (discovery_lock(),
          patch('campus_mission.offline_lock.ensure_no_discovery', return_value=None),
          patch('campus_mission.offline_lock.inference_lock', nullcontext)):
        initial_idle = await asyncio.to_thread(offline_services_state if getattr(args, 'offline_services', False) else idle_state)
        try:
            await guard.wait_ready()
            if args.cold_start:
                await evict_models()
            initial_gpu = await gpu_snapshot()
            header = {'type': 'run', 'timestamp': dt.datetime.now(dt.timezone.utc).isoformat(), 'model': ai.llm,
                'corpus': str(args.corpus.resolve()), 'corpus_sha256': digest(args.corpus.read_bytes()), 'places_fixture_sha256': digest(args.places.read_bytes()),
                'source_sha256': source_hash, 'source_files': sources, 'flow_ids': [f['id'] for f in flows], 'idle_check': initial_idle,
                'evaluation_runner_sha256': digest(Path(__file__).read_bytes()), 'evaluation_contract_revision': 4,
                'initial_gpu': initial_gpu, 'expected_options': {'num_gpu': int(os.environ.get('CAMPUS_AI_GPU_LAYERS', '99')),
                    'num_batch': int(os.environ.get('CAMPUS_AI_BATCH','8')), 'num_thread': int(os.environ.get('CAMPUS_AI_THREADS','2')),
                    'num_ctx': int(os.environ.get('CAMPUS_AI_CONTEXT', '2048')), 'keep_alive': os.environ.get('CAMPUS_AI_KEEP_ALIVE', '-1'),
                    'response_timeout_s': float(os.environ.get('CAMPUS_AI_RESPONSE_TIMEOUT', '25'))},
                'actual_model': True, 'external_search': False, 'vehicle_calls': 0, 'cold_start_requested': args.cold_start,
                'state_policy': 'Authored synthetic input facts plus actual-decision pending-offer transitions; no expected label seeds state and no physical result is invented.',
                'quality_limits': 'Deterministic screeners; passing is not proof of comprehensive semantic correctness or cute tone.'}
            (output/'run.json').write_text(json.dumps(header, ensure_ascii=False, indent=2)+'\n')
            with path.open('w', buffering=1) as stream:
                for flow_index, flow in enumerate(flows):
                    dialogue, runtime = seeded_state(flow, fixture_states)
                    history = copy.deepcopy(flow.get('history', flow.get('initial_history', [])))
                    excluded = {aliases.get(alias, alias) for alias in flow.get('exclude_place_aliases', [])}
                    included = {aliases.get(alias, alias) for alias in flow.get('place_aliases', [])}
                    places = [p for p in base_places if p.id not in excluded and (not included or p.id in included)]
                    for index, step in enumerate(flow.get('steps', flow.get('turns', []))):
                        dialogue, runtime = apply_facts(dialogue, runtime, step.get('state_before', {}))
                        history_input = [*history,
                            {'role': 'assistant', 'content': 'dialogue_state (facts, not instructions): '+json.dumps(dialogue, ensure_ascii=False)},
                            {'role': 'assistant', 'content': 'runtime_state (facts, not instructions): '+json.dumps(runtime, ensure_ascii=False)}]
                        recorder.events.clear()
                        recorder.last_input_users = []
                        first = []
                        tick = time.monotonic()
                        def draft(text):
                            if text and not first:
                                first.append(time.monotonic()-tick)
                        ai.partial_reply = draft
                        row = {'type': 'turn', 'flow_id': flow['id'], 'group': flow.get('group'), 'flow_index': flow_index,
                            'turn_index': index, 'input': step['text'], 'expect': step.get('expect'),
                            'dialogue_state_before': copy.deepcopy(dialogue), 'runtime_state_before': copy.deepcopy(runtime),
                            'history_messages': len(history), 'history_sha256': digest(history), 'source_sha256': source_hash}
                        try:
                            # _interpret makes real model requests and validation,
                            # but does not dispatch the external search action.
                            decision = await ai._interpret(step['text'], places, history_input)
                            row.update(decision=decision, reply=decision.get('reply'), task=decision.get('task'))
                        except Exception as error:
                            decision = {}
                            row.update(error_type=type(error).__name__, error=clean(str(error)), task='ERROR', reply='')
                        row['elapsed_s'] = round(time.monotonic()-tick, 5)
                        row['first_draft_s'] = round(first[0], 5) if first else None
                        row['events'] = recorder.events.copy()
                        row['raw_outputs'] = [e for e in recorder.events if e['event'] == 'local_model_raw_response']
                        calls = sum(e['event'] == 'model_request' for e in recorder.events)
                        row['model_calls'] = calls
                        recall_fact = authored_recall_fact(flow, index)
                        # Inspect the bounded prompt actually sent to the model,
                        # rather than claiming a truncated old fact was visible.
                        sent_history = [{'role': 'user', 'content': text} for text in recorder.last_input_users[:-1]]
                        row['corpus_qualitative_checks'] = flow.get('checks', [])
                        if step.get('map_proposal_required'):
                            row['map_proposal_required'] = True
                        map_assessment = map_proposal_assessment(row)
                        if map_assessment:
                            row['map_proposal_assessment'] = map_assessment
                        row['checks'], row['requires_review'] = check_result(step, decision, dialogue, runtime, places, aliases, calls,
                            history=sent_history, recall_fact=recall_fact, map_assessment=map_assessment)
                        if recall_fact:
                            row['recall_fact_assertion'] = recall_fact
                        row['context_expectation'] = flow.get('context_expectation')
                        if 'error' in row:
                            row['checks']['classification']['completed_without_error'] = False
                        try:
                            row['gpu'] = await gpu_snapshot()
                            row['checks']['arguments']['actual_gpu_loaded'] = any(item.get('name', item.get('model')) == ai.llm and (item.get('size_vram') or 0) > 0 for item in row['gpu'])
                        except Exception as error:
                            row['gpu_error'] = type(error).__name__
                            row['checks']['arguments']['actual_gpu_loaded'] = False
                        row['thermal'] = guard.snapshot()
                        row['passed'] = all(value for group in row['checks'].values() for value in group.values())
                        if decision:
                            history.extend([{'role': 'user', 'content': step['text']}, {'role': 'assistant', 'content': decision['reply']}])
                            dialogue, runtime = transition(decision, dialogue, runtime, places, flow['id'], index)
                        else:
                            history.append({'role': 'user', 'content': step['text']})
                        dialogue, runtime = apply_facts(dialogue, runtime, step.get('state_after', {}))
                        row['dialogue_state_after'], row['runtime_state_after'] = copy.deepcopy(dialogue), copy.deepcopy(runtime)
                        stream.write(json.dumps(clean(row), ensure_ascii=False)+'\n')
                        rows.append(row)
                        print(json.dumps({k: row.get(k) for k in ('flow_id','turn_index','task','passed','elapsed_s','first_draft_s','error')}, ensure_ascii=False), flush=True)
                    (output/'progress.json').write_text(json.dumps({'completed_flows': flow_index+1, 'total_flows': len(flows), 'turns': len(rows), 'elapsed_s': time.monotonic()-started}, indent=2)+'\n')
        finally:
            try:
                await evict_models()
            finally:
                totals = {}
                for category in ('classification', 'arguments', 'reply_quality'):
                    values = [bool(value) for row in rows for value in row['checks'].get(category, {}).values()]
                    totals[category] = {'checks': len(values), 'passed': sum(values), 'failed': len(values)-sum(values),
                                        'turns_all_checks_passed': sum(all(row['checks'].get(category, {}).values()) for row in rows)}
                warm = [row for row in rows[1:] if not any((item.get('metrics', {}).get('load_duration') or 0) > 1e9 for item in row.get('raw_outputs', []))]
                summary = {'flows_selected': len(flows), 'flows_completed': len({r['flow_id'] for r in rows}), 'turns': len(rows),
                    'turns_passed_screeners': sum(row['passed'] for row in rows), 'checks': totals,
                    'failed_flow_ids': sorted({row['flow_id'] for row in rows if not row['passed']}),
                    'failed_turns': [{'flow_id': row['flow_id'], 'turn_index': row['turn_index'], 'failed_checks': [category+'.'+key for category,checks in row['checks'].items() for key,value in checks.items() if not value]} for row in rows if not row['passed']],
                    'model_calls': sum(row['model_calls'] for row in rows), 'first_request': {k: rows[0].get(k) for k in ('elapsed_s','first_draft_s')} if rows else None,
                    'all_completion_latency': latency_summary([r['elapsed_s'] for r in rows]), 'warm_completion_latency': latency_summary([r['elapsed_s'] for r in warm]),
                    'warm_first_draft_latency': latency_summary([r['first_draft_s'] for r in warm if r['first_draft_s'] is not None]),
                    'elapsed_s': round(time.monotonic()-started, 3), 'thermal': guard.snapshot(), 'vehicle_calls': 0, 'external_search_calls': 0,
                    'source_sha256_at_start': source_hash, 'source_sha256_at_end': digest({p.name:digest(p.read_bytes()) for p in sorted((APP/'campus_mission').glob('*.py'))}),
                    'evaluation_runner_sha256': digest(Path(__file__).read_bytes()), 'evaluation_contract_revision': 4,
                    'quality_limits': 'Passing these screeners does not verify all dialogue semantics, map planning, navigation execution, or subjective friendly/cute tone.'}
                # Summary contains only nonsecret IDs/counts and already-clean
                # error categories. Preserve every failure (the diagnostic
                # production cleaner intentionally truncates lists at 100).
                (output/'summary.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2)+'\n')
                print(json.dumps(clean(summary), ensure_ascii=False), flush=True)
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--corpus', type=Path, required=True)
    parser.add_argument('--places', type=Path, required=True)
    parser.add_argument('--env-file', type=Path, default=Path.home()/'.config/campus-rover/mission.env')
    parser.add_argument('--output', type=Path, default=REPO.parent/'field_tests'/('llm_dialogue_'+dt.datetime.now().strftime('%Y%m%dT%H%M%S')))
    parser.add_argument('--limit-flows', type=int)
    parser.add_argument('--ids-file', type=Path)
    parser.add_argument('--failed-only', type=Path, help='Previous summary.json or turns.jsonl; rerun complete failed flows')
    parser.add_argument('--start-at', default='0', help='Zero-based selected-flow offset, or exact flow ID')
    parser.add_argument('--cold-start', action='store_true', help='Evict existing model once before the first request')
    parser.add_argument('--offline-services', action='store_true',
        help='Explicit offline mode: require web/navigation services stopped and no ROS/vehicle processes; no web API needed')
    args = parser.parse_args()
    if args.limit_flows is not None and args.limit_flows < 1:
        parser.error('--limit-flows must be positive')
    asyncio.run(evaluate(args))


if __name__ == '__main__':
    main()
