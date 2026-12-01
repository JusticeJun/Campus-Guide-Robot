"""Validated mission proposals; local Ollama by default, optional cloud backend."""
import asyncio
from contextlib import AsyncExitStack, asynccontextmanager
from contextvars import ContextVar
import json
import math
import os
import re
import time
import urllib.error
import urllib.request
from .evaluation import record, active_recorder
from .photo_analysis import analyze_photos, analyze_view


class IntentValidationError(ValueError):
    """The model's repaired intent is still invalid. Its message is safe to display."""


class AI:
    model_dialogue = True
    def __init__(self):
        self.provider = os.environ.get('CAMPUS_AI_PROVIDER', 'ollama')
        self.key = os.environ.get('OPENAI_API_KEY', '')
        self.llm = os.environ.get('CAMPUS_LLM_MODEL', 'campus-qwen35-text:4b' if self.provider=='ollama' else 'qwen3:4b-instruct')
        self.vlm = os.environ.get('CAMPUS_VLM_MODEL', 'qwen3-vl:2b-instruct')
        self.resources = None
        self.local_lock = asyncio.Lock()
        self._vision_batch = ContextVar('mission_vision_batch', default=None)
        self.progress = lambda phase, message: None
        self.partial_reply = lambda text: None
        self.retire_review = lambda: None

    @property
    def enabled(self):
        return self.provider == 'ollama' or bool(self.key)

    async def request(self, payload):
        from .offline_lock import ensure_no_discovery
        started = time.monotonic()
        token = active_recorder.set(getattr(self, 'evaluation', None))
        record(self, 'model_request', provider=self.provider, payload=payload)
        try:
            ensure_no_discovery()
            result = await self._request(payload)
            record(self, 'model_response', model=payload.get('model'), result=result,
                   elapsed_s=time.monotonic()-started)
            return result
        except BaseException as exc:
            record(self, 'model_error', model=payload.get('model'),
                   error_type=type(exc).__name__, elapsed_s=time.monotonic()-started)
            raise
        finally:
            active_recorder.reset(token)

    @asynccontextmanager
    async def _local_session(self, keep_text=False):
        from .offline_lock import inference_lock
        async with self.local_lock:
            # Claim the runner before any cleanup path, through verified eviction.
            with inference_lock():
                if self.resources:
                    self.resources.inference_active = True
                success = False
                try:
                    yield
                    success = True
                finally:
                    try:
                        if self.resources and success and keep_text:
                            self.resources.phase, self.resources.message = 'idle', '대화 모델 대기 · 주행 준비 전 자동 해제'
                        else:
                            from .local_ai import evict_models
                            operation = self.resources.release() if self.resources else evict_models()
                            # A second cancel during final eviction must not let
                            # navigation acquire the interlock with a runner still loaded.
                            release = asyncio.create_task(operation)
                            cancelled = False
                            while not release.done():
                                try:
                                    await asyncio.shield(release)
                                except asyncio.CancelledError:
                                    cancelled = True
                            release.result()
                            if cancelled:
                                raise asyncio.CancelledError
                    finally:
                        if self.resources:
                            self.resources.inference_active = False

    async def _request(self, payload):
        if self.provider == 'ollama':
            from .local_ai import local_request
            batch = self._vision_batch.get()
            if batch and payload['model'] == self.vlm:
                stack, state = batch
                if not state:
                    await stack.enter_async_context(self._local_session())
                    if self.resources:
                        await self.resources.suspend_navigation()
                    state.append(True)
                return await local_request(payload, thermal=getattr(self.resources,'thermal',None),
                                           keep_warm=True, progress=self.progress)
            if batch and batch[1]:
                await batch[0].aclose()  # Release vision memory before text synthesis.
                batch[1].clear()
            keep_text = bool(self.resources and payload.get('model') == self.llm)
            async with self._local_session(keep_text=keep_text):
                if self.resources:
                    await self.resources.suspend_navigation()
                return await local_request(payload, thermal=getattr(self.resources, 'thermal', None),
                    keep_warm=keep_text, progress=self.progress,
                    interactive=payload.get('model') == self.llm,
                    on_content=(lambda content: self._draft_reply(content, payload.get('_reply_runtime')))
                        if payload.get('_stream_reply') else None)
        if not self.key:
            raise ValueError('API 키가 없습니다. 장소 버튼으로 이동·촬영을 먼저 이용할 수 있습니다.')

        def perform():
            body = {'store': False, 'max_output_tokens': 2400,
                    **{key: value for key, value in payload.items() if not key.startswith('_')}}
            req = urllib.request.Request('https://api.openai.com/v1/responses',
                data=json.dumps(body).encode(), headers={'Authorization':'Bearer '+self.key,
                                                       'Content-Type':'application/json'})
            try:
                with urllib.request.urlopen(req, timeout=60) as response:
                    result = json.load(response)
            except urllib.error.HTTPError as exc:
                # Never reflect provider bodies (may include prompts/keys) into logs.
                raise RuntimeError(f'모델 API 오류 ({exc.code}). 결제·모델 접근 권한·사용량을 확인하세요.') from None
            except (urllib.error.URLError, TimeoutError):
                raise RuntimeError('모델 API 연결 실패 또는 응답 지연. 임무 상태에서 다시 확인할 수 있습니다.') from None
            if result.get('status') != 'completed':
                raise RuntimeError('모델이 응답을 완료하지 못했습니다. 요청을 짧게 바꿔 다시 시도하세요.')
            return result
        return await asyncio.to_thread(perform)

    async def interpret(self, prompt, places, history=None):
        # Every natural-language turn is interpreted by the model. KV caching
        # reuses computation, never canned replies or cached decisions.
        try:
            decision = await self._interpret(prompt, places, history)
        except IntentValidationError as invalid:
            # Invalid arguments must never dispatch an action. The language
            # model can still ask about the ambiguity in this conversation.
            from .local_dialogue import model_context
            from .reply_evidence import reply_issue
            dialogue, facts, runtime = model_context(history)
            try:
                clarification = await self._answer_from_facts(prompt, dialogue[-4:], facts,
                    '요청을 처리하기 전에 불명확한 부분 한 가지만 한국어 질문으로 물으세요. '
                    '이미 정해진 대상이나 작업을 반복해서 묻거나 현장 사실과 작업 실행을 주장하지 마세요.')
            except (ValueError, RuntimeError, TimeoutError):
                raise invalid from None
            if not re.fullmatch(r'[^.!?。！？\n]{2,180}[?？]', clarification) or reply_issue(clarification,'chat',runtime):
                raise invalid
            return {'task':'chat', 'place_id':'', 'category':'', 'nearest':False,
                    'question':'', 'reply':clarification}
        if decision['task'] in ('search', 'locate'):
            from .web_search import answer_question
            query = decision.get('question') or prompt
            from .web_search import search_terms
            from .semantic_vocabulary import named_features
            query=search_terms(query)
            school = bool(re.search(r'부경|pknu|pukyong|우리\s*(학교|대학)', prompt+' '+query, re.I))
            if named_features(prompt,places) and not re.search(r'부경|pknu|pukyong',query,re.I):
                query='부경대학교 '+query;school=True
            explicit_school = bool(re.search(r'부경|pknu|pukyong', prompt, re.I))
            original = search_terms(prompt)
            if explicit_school and (not re.search(r'부경|pknu|pukyong', query, re.I)
                                    or re.search(r'(?:검색어|검색\s*대상)\s*[:：]', query)):
                query = original
            from .web_search import SearchAnswerError
            try:
                try:
                    reply = await answer_question(self, prompt, query, school)
                except SearchAnswerError as error:
                    # A keyword summary can lose the subject or retrieve a
                    # namesake. Retry an explicit school question as written.
                    if error.code != 'no_evidence' or original == query or not explicit_school:
                        raise
                    try:
                        reply = await answer_question(self, prompt, original, school)
                    except SearchAnswerError as retry_error:
                        if error.sources and not retry_error.sources:
                            raise error
                        raise
            except SearchAnswerError as error:
                record(self, 'search_answer_unavailable', code=error.code)
                return {'task': 'chat', 'place_id': '', 'category': '', 'nearest': False,
                        'question': '', 'reply': error.notice, '_system_event': True}
            return {'task': 'chat', 'place_id': '', 'category': '', 'nearest': False,
                    'question': '', 'reply': reply}
        return decision

    async def _interpret(self, prompt, places, history=None, _repair_issue=None, _plan_edit=None):
        # Bound previous dialogue so it cannot evict the current instruction
        # and registered-place list from the small on-device context window.
        from .local_dialogue import CONTROLS, UnresolvedPlanEdit, available_intents, dialogue_state, model_context, plan_edit_context, relevant_places
        available_state = dialogue_state(history)
        dialogue, facts, runtime = model_context(history)
        from .dialogue_history import recent_messages
        if self.provider == 'ollama':
            recent = recent_messages(dialogue, 2400, lambda m: len(m['content']))
        else:
            recent, characters = [], 0
            for item in reversed((history or [])[-12:]):
                if characters + len(item['content']) <= 2400:
                    recent.insert(0, item)
                    characters += len(item['content'])
        shown_places = relevant_places(places, prompt, recent, available_state) if self.provider == 'ollama' else places
        from .semantic_vocabulary import facility_referents
        described_area = next((p for p in shown_places if getattr(p,'category','')=='map_area'), None)
        facilities = facility_referents(prompt, places) if not _plan_edit else []
        from .intent_request import intent_request
        from .local_dialogue import TASKS
        payload, edits = intent_request(self.llm, self.provider, prompt, places, shown_places, recent,
                                        facts, available_state, runtime, _plan_edit, facilities, _repair_issue)
        from .intent_grounding import validate_model_intent
        data = {}
        try:
            result = await self.request(payload)
        except json.JSONDecodeError as exc:
            record(self,'intent_validation_error', issue=str(exc))
            if _repair_issue:
                raise IntentValidationError('모델의 응답 형식을 확인하지 못했어요.') from None
            return await self._interpret(prompt, places, history, _repair_issue='응답은 JSON 객체 하나여야 합니다.', _plan_edit=_plan_edit)
        try:
            calls = [x for x in result.get('output',[]) if x.get('type')=='function_call' and x.get('name')=='propose_mission']
            if len(calls) != 1:
                raise ValueError('임무 해석 결과가 올바르지 않습니다.')
            data = json.loads(calls[0].get('arguments') or 'null')
            if not isinstance(data, dict):
                raise ValueError('임무 응답은 JSON 객체 하나여야 합니다.')
            wire_intent = data.get('intent')
            if self.provider == 'ollama' and 'intent' in data:
                from .local_dialogue import decode_intent
                properties = payload['tools'][0]['parameters']['properties']
                if _plan_edit and _plan_edit['targets'] and wire_intent in ('unresolved','clarify'):
                    raise UnresolvedPlanEdit()
                if wire_intent not in properties['intent']['enum']:
                    raise ValueError('현재 대화 단계에서 처리할 수 없는 응답입니다.')
                if data.get('target','') not in properties['target']['enum'] and _plan_edit:
                    raise ValueError('현재 수정 중인 지도 후보에 해당하는 target을 선택해 주세요.')
                if wire_intent == 'keep_task':
                    data = {**data,'intent':available_state['pending_plan']['task']}
                data = decode_intent(data)
            if described_area and data.get('task') in ('inspect','photograph','navigate') and not data.get('place_id') and not data.get('nearest') and not facilities:
                data['place_id'] = described_area.id
            if data.get('requested_task') is None:
                data.pop('requested_task',None)
            required={'task','place_id','category','nearest','question','reply'}
            if (not required <= set(data) or not set(data) <= required|{'selection','requested_task'}
                    or data['task'] not in TASKS):
                raise ValueError('지원하지 않는 임무 응답입니다.')
            if (data['place_id'] != '' and not any(p.id == data['place_id'] for p in places)) or type(data['nearest']) is not bool:
                raise ValueError('등록되지 않은 장소 응답입니다.')
            for k in ('category','question','reply'):
                if not isinstance(data[k],str) or len(data[k]) > 2000:
                    raise ValueError('임무 응답의 형식이 올바르지 않습니다.')
            if not data['reply'].strip():
                raise ValueError('대화 답변을 만들지 못했습니다. 다시 말씀해 주세요.')
            if data['task'] in CONTROLS and data['task'] not in available_intents(available_state):
                raise ValueError('현재 화면에서 확인할 수 없는 제안입니다.')
            if 'requested_task' in data and (data['task'] != 'clarify' or data['requested_task'] not in ('navigate','photograph','inspect')):
                raise ValueError('확인 중인 작업 종류가 올바르지 않습니다.')
            missing_objective = data['task'] in ('navigate','photograph','inspect') and not data['question'].strip()
            if _plan_edit and missing_objective:
                raise ValueError('수정 후 전체 작업 목적과 그대로 둘 위치·범위를 objective에 써 주세요.')
            pending = available_state.get('pending_plan')
            edit = None
            if self.provider == 'ollama' and pending and not _plan_edit and (
                    missing_objective or data['task'] in ('revise_plan','correct_origin','confirm_destination','cancel')
                    or (data['task']=='clarify' and not data.get('requested_task'))):
                edit = plan_edit_context(data, prompt, shown_places, pending)
            if _plan_edit and _plan_edit['has_arguments']:
                if data['task'] not in edits or (data['task'] in ('navigate','photograph','inspect')
                        and _plan_edit['targets'] and data['place_id'] not in _plan_edit['targets']):
                    raise ValueError('구체적인 변경은 실제 수행할 작업과 해당 장소 ID로 선택해 주세요.')
            if not edit or not edit['has_arguments']:
                grounded = validate_model_intent(data, prompt, shown_places)
                if (len(facilities)>1 and grounded['task'] in ('inspect','photograph','navigate')
                        and not available_state.get('pending_plan') and not available_state.get('pending_choices')):
                    # The action is understood. Ask only which actual map
                    # feature the user meant, without rerunning intent routing.
                    names = [p.name for p in facilities]
                    reply = await self._answer_from_facts(prompt, [], {'지도 후보':names},
                        '사용자가 원하는 일은 이미 알았어요. 후보들의 이름을 보고 어느 곳을 뜻하는지 한 문장으로 물으세요.')
                    clarification = {**grounded, 'task':'clarify','requested_task':grounded['task'],
                                     'place_id':'','question':'','reply':reply,'_candidate_ids':[p.id for p in facilities]}
                    from .reply_evidence import reply_issue
                    if reply_issue(reply,'clarify',runtime) or not all(name in reply for name in names):
                        clarification.update(reply=' · '.join(f'{i}번 {name}' for i,name in enumerate(names,1)),
                                             _system_event=True)
                    return clarification
                if facilities:
                    from .intent_grounding import validate_facility_reference
                    grounded = validate_facility_reference(grounded, prompt, facilities, available_state, runtime, shown_places)
        except UnresolvedPlanEdit:
            raise
        except ValueError as exc:
            record(self,'intent_validation_error',proposed=data,issue=str(exc))
            if _repair_issue:
                if _plan_edit and _plan_edit['has_arguments']:
                    raise UnresolvedPlanEdit() from None
                raise IntentValidationError('요청의 대상이나 범위를 확실히 정하지 못했어요. 조금만 더 설명해 주세요.') from None
            return await self._interpret(prompt,places,history,_repair_issue=str(exc),_plan_edit=_plan_edit)
        if edit:
            if edit['has_arguments']:
                self.retire_review()
            try:
                return await self._interpret(prompt,places,history,_plan_edit=edit)
            except UnresolvedPlanEdit:
                raise
            except Exception as error:
                if edit['has_arguments']:
                    record(self,'plan_edit_unresolved',error_type=type(error).__name__,message=str(error))
                    raise UnresolvedPlanEdit() from error
                raise
        # A fluent chat prediction can contain a date, rate or URL the model
        # supplied from memory. Resolve the question before showing that claim.
        if grounded['task'] == 'chat' and wire_intent in ('chat', None):
            from .reply_evidence import factual_details
            details = factual_details(grounded['reply'])
            if details:
                supplied = ' '.join([prompt, *(m['content'] for m in recent if m['role'] == 'user')])
                if details - factual_details(supplied):
                    grounded = await self._resolve_factual_chat(prompt, recent, grounded)
        if grounded['task'] in ('search', 'locate'):
            # interpret() replaces the provisional model reply with a cited
            # answer. Never try to polish or publish a date from model memory.
            record(self, 'intent_validated', proposed=data, executed_intent=grounded)
            return grounded
        if pending and not _plan_edit and grounded['task'] in ('navigate','photograph','inspect'):
            self.retire_review()
        from .reply_evidence import (destination_review_sentence, supported_plan_sentence, reply_issue, quantity_issue,
                                     unsupported_site_report, requests_destination_review)
        if (not _repair_issue and grounded['task'] in ('status','chat')
                and unsupported_site_report(grounded['reply'], grounded['task'], runtime)):
            return await self._interpret(prompt, places, history,
                _repair_issue='현장 상태를 확인한 증거가 없습니다. 사용자가 전에 한 일의 기록을 묻는지 새로 현장을 살펴달라는지 원문을 다시 해석하세요.',
                _plan_edit=_plan_edit)
        quantity = None
        if grounded['task'] in ('photograph','inspect'):
            from .photo_policy import requested_quantity, PhotoQuantityError
            try:
                quantity = requested_quantity(grounded['task'], prompt)
            except PhotoQuantityError:
                # The planner surfaces the supported camera range before it
                # publishes a plan. Do not invent a replacement quantity here.
                pass
        issue = reply_issue(grounded['reply'], grounded['task'], runtime) or quantity_issue(grounded['reply'], quantity, grounded['task'])
        from .reply_evidence import mixed_script_token
        mixed = mixed_script_token(grounded['reply'])
        if mixed and mixed[0] not in prompt and grounded['task'] == 'chat':
            # A capabilities answer can contain an independent, complete
            # description before the corrupted sentence. Preserve model wording.
            sentences = re.findall(r'[^.!?。！？\n]+[.!?。！？](?=\s|$)', grounded['reply'])
            clean = ' '.join(part.strip() for part in sentences if not mixed_script_token(part))
            if wire_intent == 'capability' and clean and not issue:
                grounded['reply'] = clean
            else:
                issue = issue or '다른 언어의 글자가 단어 중간에 섞였어요. 같은 뜻을 자연스러운 한국어로 답하세요.'
        target_name = next((p.name for p in shown_places if p.id==grounded['place_id']), '')
        if _plan_edit and _plan_edit['targets'] and grounded['task'] in ('navigate','photograph','inspect'):
            from .local_dialogue import edit_review_question
            question = edit_review_question([grounded['reply'], _plan_edit.get('proposed_reply')], target_name,
                                            _plan_edit['targets'], shown_places, grounded['task'], runtime)
            grounded = {**grounded,'reply':question}
            if not question:
                grounded['_review_card_only'] = True
            record(self,'intent_validated',proposed=data,executed_intent=grounded)
            return grounded
        if (not issue and self.provider == 'ollama' and grounded['task'] in ('navigate','photograph','inspect')
                and not requests_destination_review(grounded['reply'],target_name)):
            issue = '지도에 표시할 도착점이 맞는지 사용자에게 물어보세요.'
        if wire_intent == 'building_name':
            code, name = next(iter(available_state['building_codes'].items()))
            answer = grounded['reply']
            if name not in answer or reply_issue(answer, 'chat', runtime):
                try:
                    answer = await self._answer_from_facts(prompt, [], {'건물번호':code, '지도 이름':name},
                        '확인된 건물 이름을 포함해 질문에 바로 답하세요. 주소나 실내 위치를 추측하지 마세요.')
                except (RuntimeError, ValueError, TimeoutError):
                    answer = ''
            if name in answer and not reply_issue(answer, 'chat', runtime):
                grounded['reply'] = answer
            else:
                grounded.update(reply=f'{code} · {name}', _system_event=True)
            record(self, 'intent_validated', proposed=data, executed_intent=grounded)
            return grounded
        if wire_intent == 'map_info':
            from .semantic_vocabulary import named_features
            matches = named_features(prompt, shown_places)
            if matches:
                # This turn asks what the map contains. An appended promise
                # to travel or a destination approval question has no effect.
                from .reply_evidence import map_information_sentence
                names = list(dict.fromkeys(p.name for p in matches))
                reply = map_information_sentence(grounded['reply'], names, runtime)
                if not reply:
                    map_facts = {'지도에서 찾은 장소':names}
                    if pending and pending.get('target_name'):
                        map_facts['현재 제안한 관찰 위치'] = pending['target_name']
                    try:
                        explanation = await self._answer_from_facts(prompt, [], map_facts,
                            '장소가 지도에서 확인된다는 답을 장소 이름을 넣어 한 문장으로 해요. 사용자가 같은 내용을 다시 설명하게 하지 마세요.')
                        reply = map_information_sentence(explanation, names, runtime)
                    except (ValueError, RuntimeError, TimeoutError):
                        pass  # The map lookup remains valid if its explanation fails.
                grounded['reply'] = reply or ('지도에서 찾은 장소 · '+' · '.join(names))
                if not reply:
                    grounded['_system_event'] = True
                record(self,'intent_validated',proposed=data,executed_intent=grounded)
                return grounded
        from .visual_observation import report_subject
        cafe_visit = (grounded['task'] == 'inspect' and target_name and not _plan_edit
                      and report_subject(prompt, target_name) == 'cafe')
        if cafe_visit:
            from .photo_policy import mentions_planned_images
            from .semantic_vocabulary import compact

            def describes_visit(reply):
                text = compact(reply)
                return (compact(target_name) in text and re.search(r'영업|문[을이]?열', text)
                        and re.search(r'가서|가보|가볼|찾아가|이동|도착(?!점|지|위치)|방문|들러', text)
                        and re.search(r'(?:확인|살펴|알아보).*(?:게요|겠|예정|계획|볼까요|릴까요)', text)
                        and not re.search(r'(?:물어|여쭤|질문해)(?:볼|드릴)?게요', text)
                        and not (reply_issue(reply, 'inspect', runtime) or quantity_issue(reply, quantity, 'inspect')
                                 or mentions_planned_images(reply)))

            if not describes_visit(grounded['reply']):
                # The destination card already asks for confirmation. Let the
                # model concentrate on answering the request in its own words.
                guidance = ('방문할 장소 이름과 거기서 확인하려는 내용을 담아 '
                            '사용자의 부탁을 반영해 한 문장의 친근한 해요체로 마무리하세요. 위치 확인은 지도 카드가 맡아요.')
                record(self, 'model_reply_evidence_issue', task='inspect', issue=issue or guidance)
                try:
                    reply = await self._answer_from_facts(prompt, [],
                        {'목적지':target_name, '작업 목적':grounded['question'], '단계':'도착점 확인 대기'}, guidance)
                except ValueError:
                    reply = ''
                if not describes_visit(reply):
                    reply = ''
                    grounded['_review_card_only'] = True
                grounded['reply'] = reply
        elif wire_intent == 'catalog':
            # Manager supplies every saved Place plus optional semantic labels
            # and temporary pins. Provenance of a saved coordinate (operator,
            # survey, current rover pose, etc.) is independent of membership.
            from .catalog import Place
            names = [p.name for p in places if isinstance(p, Place)]
            listing = ' · '.join(names)
            grounded.update(reply=f'이 지도에 등록된 목적지 {len(names)}곳'+('\n'+listing if listing else ''),
                            _system_event=True)
            # A long or duplicate-name catalog remains available verbatim even
            # when a 128-token answer cannot represent every entry reliably.
            if names and len(listing) <= 96 and len(set(names)) == len(names):
                evidence = {'저장된 목적지':names, '등록 수':len(names)}
                try:
                    reply = await self._answer_from_facts(prompt, recent, evidence,
                        '현재 지도에 등록된 목적지 이름을 빠짐없이 원문대로 안내하세요. 다른 이름이나 장소 설명은 덧붙이지 마세요.')
                except (ValueError,RuntimeError,TimeoutError):
                    reply = ''
                # Match each listed name once, longest first for shared prefixes.
                remaining = reply
                for name in sorted(names,key=len,reverse=True):
                    if name not in remaining: break
                    remaining = remaining.replace(name,' ',1)
                else:
                    other_names = {p.name for p in places} - set(names)
                    other_mentioned = any(name and (name in remaining or
                        (name in reply and not any(name in saved for saved in names))) for name in other_names)
                    if not other_mentioned and not reply_issue(reply,'chat',runtime):
                        grounded['reply'] = reply
                        grounded.pop('_system_event',None)
        elif issue:
            evidence = {'task':grounded['task'], '목적지':target_name, 'facts':facts}
            record(self, 'model_reply_evidence_issue', task=grounded['task'], issue=issue)
            # A correction changes only the answer. The selected target, task
            # and approval state remain bound to the validated decision.
            physical = grounded['task'] in ('navigate','photograph','inspect')
            if physical:
                evidence.update({'작업 목적':grounded['question'], '현재 단계':'도착점 제안. 사용자의 위치 확인 대기.'})
                if quantity:
                    evidence['사용자가 지정한 사진 수량'] = quantity
                existing = destination_review_sentence(grounded['reply'],target_name)
                proposal = supported_plan_sentence(grounded['reply'],target_name,grounded['task'],runtime,quantity)
                if existing and not reply_issue(existing,grounded['task'],runtime) and not quantity_issue(existing,quantity,grounded['task']):
                    reply = ' '.join(dict.fromkeys(s for s in (proposal,existing) if s))
                else:
                    if grounded['task'] == 'navigate':
                        # A valid movement proposal already has a destination
                        # review card. Its existence does not depend on prose.
                        grounded.update(reply='', _review_card_only=True)
                        record(self, 'intent_validated', proposed=data, executed_intent=grounded)
                        return grounded
                    try:
                        reply = await self._answer_from_facts(prompt, [], evidence,
                            '작업 목적을 넣어 지도에 제안한 지점에서 그 일을 할지 짧게 물어보세요. 사용자는 장소를 이미 알려줬어요. 로버는 아직 출발 전이에요.')
                    except (RuntimeError, ValueError, TimeoutError):
                        reply = ''
                    # Retain the model's independently understandable review
                    # question when it also produced an unsupported status.
                    question = destination_review_sentence(reply,target_name)
                    if question and (reply_issue(reply,grounded['task'],runtime) or quantity_issue(reply,quantity,grounded['task'])):
                        reply = question
                    if proposal and question == reply and proposal != reply:
                        reply = proposal+' '+reply
            else:
                reply = await self._answer_from_facts(prompt, recent, evidence, issue)
            if ((mixed and mixed[0] not in prompt and mixed_script_token(reply))
                    or reply_issue(reply,grounded['task'],runtime) or quantity_issue(reply,quantity,grounded['task'])
                    or (physical and not requests_destination_review(reply,target_name))):
                # The review card already asks for destination confirmation.
                # If only the follow-up wording failed, keep a supported
                # model-written proposal and let that card ask the question.
                reply = supported_plan_sentence(grounded['reply'],target_name,grounded['task'],runtime,quantity) if physical else ''
                if not reply and physical:
                    grounded['_review_card_only'] = True
                elif not reply:
                    raise ValueError('답변과 실제 임무 기록을 일치시키지 못했어요.')
            grounded = {**grounded,'reply':reply}
        if grounded['task'] == 'inspect':
            from .photo_policy import mentions_planned_images
            # Only the completed report knows which images were actually used.
            # Keep the model's remaining proposal and the existing review card.
            if mentions_planned_images(grounded['reply']):
                sentences = re.findall(r'[^.!?。！？\n]+[.!?。！？]*', grounded['reply'])
                grounded['reply'] = ' '.join(s.strip() for s in sentences if not mentions_planned_images(s)).strip()
                if not grounded['reply']:
                    grounded['_review_card_only'] = True
        record(self, 'intent_validated', proposed=data, executed_intent=grounded)
        return grounded

    async def _resolve_factual_chat(self, prompt, recent, decision):
        from .reply_evidence import factual_details, reply_issue
        # No mission controls in this pass. Real-world claims need sources,
        # while fiction, arithmetic and conversation can remain self-contained.
        fallback = {**decision, 'task':'search', 'question':prompt, 'reply':''}
        schema = {'type':'object', 'properties':{
            'kind':{'type':'string','enum':['search','clarify','chat','creative','calculate']}, 'text':{'type':'string'}},
            'required':['kind','text'], 'additionalProperties':False}
        try:
            result = await self.request({'model':self.llm, '_max_tokens':112,
                'instructions':'마지막 질문에 외부 자료가 필요하면 search와 대상·범위가 분명한 검색어를 쓰세요. '
                    '대상이나 기준을 모르면 clarify와 이를 확인하는 질문 하나를 쓰세요. '
                    '감정이나 사용자가 준 정보로 답하면 chat, 지어내 달라는 요청은 creative, 수학 계산이면 calculate와 답을 쓰세요. '
                    '이전 화제는 마지막 질문에서 가리킨 경우에만 써요. 외부 사실을 기억으로 덧붙이지 마세요.',
                'input':[*recent[-4:], {'role':'user','content':prompt}],
                'text':{'format':{'type':'json_schema','name':'fact_scope','strict':True,'schema':schema}}})
            content = ''.join(c.get('text','') for m in result.get('output',[]) if m.get('type')=='message'
                              for c in m.get('content',[]) if c.get('type')=='output_text')
            data = json.loads(content)
            kind, text = data['kind'], data['text'].strip()
            if kind == 'search' and text:
                return {**fallback,'question':text}
            self_contained = kind in ('creative', 'calculate') and '://' not in text
            if (text and not reply_issue(text,'chat',{})
                    and (self_contained or (not factual_details(text) and
                         (kind == 'chat' or (kind == 'clarify' and text.endswith(('?', '？'))))))):
                return {**decision, 'reply':text}
        except (ValueError, KeyError, TypeError, AttributeError, RuntimeError, TimeoutError):
            pass
        return fallback

    async def _answer_from_facts(self, prompt, recent, evidence, guidance):
        response = await self.request({'model':self.llm, '_max_tokens':128,
            'instructions':'백경이로서 실제 기록에 맞게 한두 문장의 다정한 한국어 해요체로 답하세요. '
                +guidance+' 자료 '+json.dumps(evidence,ensure_ascii=False,separators=(',',':')),
            'input':[*recent, {'role':'user','content':prompt}],
            'text':{'format':{'type':'json_schema','name':'grounded_reply','strict':True,'schema':{
                'type':'object','properties':{'reply':{'type':'string','minLength':1}},'required':['reply'],
                'additionalProperties':False}}}})
        content = ''.join(c.get('text','') for item in response.get('output',[]) if item.get('type')=='message'
                          for c in item.get('content',[]) if c.get('type')=='output_text')
        reply = json.loads(content).get('reply', '')
        if not isinstance(reply,str) or not reply.strip():
            raise ValueError('실제 기록을 바탕으로 답변을 만들지 못했어요.')
        return reply.strip()

    def _draft_reply(self, content, runtime=None):
        from .local_dialogue import draft_reply
        from .reply_evidence import reply_issue
        from .reply_evidence import mixed_script_token, factual_details
        text = draft_reply(content)
        if runtime is not None:
            # A partial Korean verb can change polarity at the end. Publish
            # complete checked sentences while the remaining reply generates.
            ends = list(re.finditer(r'[.!?。！？](?=\s|$)', text))
            text = text[:ends[-1].end()] if ends else ''
            if text and (reply_issue(text,'chat',runtime) or mixed_script_token(text) or factual_details(text)):
                return
        if text:
            self.partial_reply(text)

    async def review_destination(self, prompt, name):
        """Ask about the actual reviewed pin after its geometry is resolved."""
        from .reply_evidence import destination_review_sentence, reply_issue
        try:
            answer = await self._answer_from_facts(prompt, [], {'지도에 표시한 목적지': name},
                '이름을 넣어서 지도에 표시한 목적지가 맞는지 한 문장으로 물으세요. 아직 출발하지 않았고 위치 설명은 필요 없어요.')
        except (RuntimeError, ValueError, TimeoutError):
            return ''
        question = destination_review_sentence(answer, name)
        if name in question and not reply_issue(question, 'navigate', {}):
            return question
        return ''

    async def map_proposal(self, facts, schema, guidance):
        payload = {'model':self.llm, '_max_tokens':480, 'instructions':guidance,
                   'input':json.dumps(facts,ensure_ascii=False,separators=(',',':')),
                   'text':{'format':{'type':'json_schema','name':'spatial_plan','strict':True,'schema':schema}}}
        result = await self.request(payload)
        return json.loads(''.join(c.get('text','') for m in result.get('output',[]) for c in m.get('content',[]) if c.get('type')=='output_text'))

    async def choose_inspection_views(self, facts, selection_schema):
        survey = 'segment_lengths_m' in facts
        guidance = ('구간마다 카메라 시야, 주행거리, 가림 가능성과 겹침, 판독 비용을 고려해 촬영 간격(m)을 하나씩 선택하세요. '
                    '제안된 통과 방향과 촬영을 마친 뒤 판독한다는 조건을 지키세요.' if survey else
                    '보기 방향, 대상이 화면 중앙에 오는 정도, 대상과의 거리와 통행 여유를 보고 필요한 촬영 위치 번호를 순서대로 선택하세요. 같은 대상을 한 시점에서 잘 볼 수 있으면 하나면 충분해요.')
        schema = {'type':'object','additionalProperties':False,'properties':{
            'selection':selection_schema,'reply':{'type':'string','minLength':1,'maxLength':220}},
            'required':['selection','reply']}
        schema['properties']['image_detail'] = {'type':'string','enum':['overview','fine_detail']}
        schema['required'].append('image_detail')
        guidance += ' 이미지 전체에서 큰 물체나 구역 상태를 판단하면 overview, 작은 글씨·표식이나 세부 식별이 필요하면 fine_detail을 골라요.'
        if survey:
            zones = facts['review_zones']
            # Separate fields let constrained decoding enforce spatial diversity
            # without fixing any actual checkpoint or image in code.
            fields = {}
            for z in range(zones):
                key = f'zone_{z+1}'
                fields[key] = {'type':'integer','minimum':math.ceil(100*z/zones),
                               'maximum':math.ceil(100*(z+1)/zones)-1 if z+1<zones else 100}
            schema['properties']['review'] = {'type':'object','properties':fields,
                                               'required':list(fields),'additionalProperties':False}
            schema['properties']['first_zone'] = {'type':'integer','minimum':1,'maximum':zones}
            schema['required'].extend(['review','first_zone'])
            guidance += (' 겹치는 사진을 줄이세요. review의 각 구간에서 가장 잘 보일 진행률(%)을 고르고 '
                         'first_zone에 가장 먼저 판독할 구간 번호를 고르세요.')
        proposal = await self.map_proposal(facts, schema, guidance+' 백경이로서 요청과 지도 계획에 근거해 무엇을 어디서 살펴볼지 설명하고 '
                                      '지도 위치가 맞는지 묻는 한두 문장의 한국어 해요체로만 답하세요. 분석 과정·선택 이유·번호·거리·제원·마크다운을 reply에 쓰지 마세요. 아직 출발 전이에요.')
        if survey:
            review = proposal.get('review') or {}
            first = proposal.get('first_zone')
            order = []
            if type(first) is int and 1<=first<=zones and all(
                    type(review.get(key)) is int and bounds['minimum']<=review[key]<=bounds['maximum']
                    for key,bounds in fields.items()):
                order = [first,*sorted((z for z in range(1,zones+1) if z!=first),key=lambda z:-abs(z-first))]
            proposal['review_percentages'] = [review.get(f'zone_{z}') for z in order]
        return proposal

    async def choose_map_candidates(self, prompt, context):
        # Short wire IDs reduce duplicated grammar/input tokens. Persistent
        # geometry hashes stay on the server and are never a user-facing name.
        options = {f'pin_{i+1}': option for i,option in enumerate(context['options'])}
        max_candidates = min(2, len({option['anchor_id'] for option in options.values()}))
        schema = {'type': 'object', 'additionalProperties': False, 'properties': {
            'candidate_ids': {'type': 'array', 'minItems': 1, 'maxItems': max_candidates,
                              'items': {'type': 'string', 'enum': list(options)}},
            'reply': {'type': 'string', 'minLength': 1, 'maxLength': 220}},
            'required': ['candidate_ids', 'reply']}
        result = await self.request({'model': self.llm, '_max_tokens': 144,
            'instructions': '당신은 캠퍼스 로버 백경이예요. 요청한 건물과 후보들의 위치·주변 여유 공간을 보고 '
                '같은 건물이면 가장 알맞은 지면 한 곳의 키를 candidate_ids에 넣으세요. 건물 자체를 구분하기 어려울 때만 두 곳을 고르세요. '
                '각 후보는 비어 있는 지면의 점이에요. 지도에 문 위치나 문 개수 자료가 없어요. '
                'reply에는 지도에 제안한 이 위치가 맞는지 묻고, 다르면 직접 표시해 달라고 다정하게 안내하세요. '
                '현재 영업 여부나 혼잡도는 아직 몰라요. 내부 번호, 거리 수치, 확인되지 않은 출입구나 현장 상태를 말하지 마세요. '
                '이미 정한 작업 목적은 유지하고 위치만 제안하세요.',
            'input': json.dumps({'request': prompt, 'action_hint': context['task'], 'door_identity_known': False,
                'anchors': context['anchors'], 'candidates': [dict(id=key,**{k: option[k] for k in
                    ('anchor_id','position','clearance_m','anchor_source','access_context') if k in option}) for key,option in options.items()]},
                ensure_ascii=False, separators=(',', ':')),
            'text': {'format': {'type': 'json_schema', 'name': 'map_destination', 'strict': True, 'schema': schema}}})
        content = ''.join(c.get('text','') for item in result.get('output',[]) if item.get('type')=='message'
                          for c in item.get('content',[]) if c.get('type')=='output_text')
        data = json.loads(content)
        ids = data.get('candidate_ids') if isinstance(data,dict) else None
        if (not isinstance(ids,list) or not 1 <= len(ids) <= max_candidates
                or any(not isinstance(value,str) or value not in options for value in ids)):
            raise ValueError('지도 후보 선택 결과를 확인하지 못했어요.')
        selected = [options[key] for key in dict.fromkeys(ids)]
        # Source array indices have no meaning in the rendered, reordered list.
        # A map pin does not establish a numbered door on the actual building.
        unverified = re.compile(r'pin[_\s-]*\d|\d+\s*번(?:째)?|\d+\s*호\s*(?:문|출입구)|'
                                r'(?:\d+|한|두|세|네|여러)\s*(?:개(?:의)?\s*)?(?:출입문|출입구|문)(?=$|[\s이으로는을과])|'
                                r'(?:정문|후문|측문|옆문)\s*(?:바로\s*)?(?:앞|뒤|옆)에?\s*(?:있|있는|넓|자리)', re.I)
        from .reply_evidence import destination_review_sentence, reply_issue
        reply = data.get('reply')
        reply = reply.strip() if isinstance(reply,str) and len(reply) <= 220 else ''
        review = destination_review_sentence(reply)
        # A selected pin supports a confirmation question, not the surrounding
        # narrative about an indoor site, crowding or entrance identity.
        reply = review if review and not unverified.search(review) and not reply_issue(review,context['task'],{}) else ''
        return {'candidate_ids': [p['id'] for p in selected], 'reply': reply}

    async def analyze(self, question, place_name, photos):
        if self.provider=='ollama' and len({p.get('stop_index',0) for p in photos})>1:
            async with AsyncExitStack() as stack:
                token = self._vision_batch.set((stack, []))
                try:
                    return await analyze_photos(self, question, place_name, photos)
                finally:
                    self._vision_batch.reset(token)
        return await analyze_photos(self, question, place_name, photos)

    async def _analyze_view(self, question, place_name, photos):
        return await analyze_view(self, question, place_name, photos)
