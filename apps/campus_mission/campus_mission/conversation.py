"""Persistent conversation and an interpret -> plan -> readiness-gated execute handoff."""
import asyncio
import json
import re
import time
import uuid
import math
import copy
import hashlib
from .evaluation import context, record
from .photo_policy import PhotoQuantityError, requested_quantity, reviewed_count
from .local_dialogue import UnresolvedPlanEdit
from .observation_task import EntranceAreaRequired, UnlocatedEntrance, UnverifiedTarget, AmbiguousTarget
from .place_clarification import NearestFacilityChoice


def origin_correction(text):
    value = re.sub(r'\s+', '', text)
    return bool(re.search(r'(출발(?:점|위치)?|시작(?:점|위치)?|(?:로봇|로버|차량|현재|지금)위치)', value)
                and re.search(r'다르|달라|틀|잘못|아니', value))


def analysis_report(result, photos):
    """Bind each visual finding to this mission's actual model inputs."""
    def findings(data):
        return {key: data[key] for key in ('summary', 'verdict', 'evidence', 'limitations', 'basis', 'assessment')
                if key in data}

    stops = {p['file']: p.get('stop_index', 0) for p in photos}
    views = []
    for group in result.get('views') or [{'result': result}]:
        detail = group['result']
        files = detail.get('input_files', [])
        if not files or any(name not in stops for name in files):
            continue
        index = group.get('stop_index', stops[files[0]])
        if all(stops[name] == index for name in files):
            views.append({**findings(detail), 'stop_index': index, 'files': files})
    if not views:
        return None
    selected = result.get('representative_file')
    if selected:
        view = next((v for v in views if selected in v['files']), None)
        if not view:
            return None
        # The model's explanation and conclusion are already in the bubble.
        report = {**findings(result), 'views':[{'stop_index':view['stop_index'],'files':[selected]}]}
        if any(photo.get('track_frame') for photo in photos):
            report['examined_files'] = list(dict.fromkeys(name for item in views for name in item['files']))
        return report
    view = next((v for v in views if v.get('verdict')=='observed'), views[0])
    return {**findings(result), 'views':[{**view,'files':view['files'][:1]}]}


class Conversation:
    def __init__(self, manager, runtime, ai):
        self.manager, self.runtime, self.ai = manager, runtime, ai
        self.evaluation = manager.evaluation
        self.db = manager.db
        self.db.execute('CREATE TABLE IF NOT EXISTS chat_messages (id TEXT PRIMARY KEY, conversation TEXT, role TEXT, text TEXT, created REAL, mission TEXT)')
        self.db.execute('CREATE INDEX IF NOT EXISTS chat_messages_conversation ON chat_messages(conversation)')
        self.db.execute('CREATE TABLE IF NOT EXISTS chat_analysis_reports (message_id TEXT PRIMARY KEY, body TEXT NOT NULL)')
        self.db.execute('CREATE TABLE IF NOT EXISTS chat_requests (key TEXT PRIMARY KEY, conversation TEXT, payload TEXT, state TEXT)')
        self.db.execute('CREATE TABLE IF NOT EXISTS chat_states (conversation TEXT PRIMARY KEY, phase TEXT, body TEXT)')
        interrupted = '서버 재시작으로 이전 요청이 중단됐습니다. 현재 상태를 확인한 뒤 다시 요청해 주세요.'
        unfinished = self.db.execute("SELECT DISTINCT conversation FROM chat_requests WHERE state NOT IN ('completed','failed','canceled','interrupted','analysis_failed','succeeded')").fetchall()
        self.db.execute("UPDATE chat_requests SET state='interrupted' WHERE state NOT IN ('completed','failed','canceled','interrupted','analysis_failed','succeeded')")
        sessions = {conversation for conversation, in unfinished}
        for conversation, body in self.db.execute("SELECT conversation,body FROM chat_states WHERE phase='running'").fetchall():
            state = json.loads(body)
            if state.get('plan_operation') == 'execute' and state.get('request_key'):
                # The mission result may have committed just before the web
                # process stopped. Deliver it without re-running inference.
                row = self.db.execute('SELECT body FROM missions WHERE request_key=?',
                                      (state['request_key']+'-execute',)).fetchone()
                mission = json.loads(row[0]) if row else None
                if mission and mission['state'] == 'succeeded' and mission.get('result'):
                    report = analysis_report(mission['result'], mission.get('photos', []))
                    if report:
                        posted = self.db.execute('''SELECT 1 FROM chat_messages m
                            JOIN chat_analysis_reports r ON r.message_id=m.id
                            WHERE m.conversation=? AND m.mission=? LIMIT 1''', (conversation, mission['id'])).fetchone()
                        if not posted:
                            self.message(conversation,'assistant',report['summary'],mission['id'],generated=True,report=report)
                        state.update(phase='completed',message=report['summary'])
                        self.db.execute('UPDATE chat_states SET phase=?,body=? WHERE conversation=?',
                                        ('completed',json.dumps(state,ensure_ascii=False),conversation))
                        sessions.discard(conversation)
                        continue
            state.update(phase='interrupted', message=interrupted)
            self.db.execute('UPDATE chat_states SET phase=?,body=? WHERE conversation=?',
                            ('interrupted',json.dumps(state,ensure_ascii=False),conversation))
            sessions.add(conversation)
        for conversation in sessions:
            self.message(conversation, 'system', interrupted)
        self.db.commit()

        self.db.execute('CREATE TABLE IF NOT EXISTS plan_previews (conversation TEXT PRIMARY KEY, body TEXT NOT NULL)')
        self.db.execute('CREATE TABLE IF NOT EXISTS place_clarifications (conversation TEXT PRIMARY KEY, body TEXT NOT NULL)')
        self.db.execute('CREATE TABLE IF NOT EXISTS map_intents (conversation TEXT PRIMARY KEY, body TEXT NOT NULL)')
        self.db.execute('CREATE TABLE IF NOT EXISTS conversation_targets (conversation TEXT PRIMARY KEY, body TEXT NOT NULL)')
        self.db.execute('CREATE TABLE IF NOT EXISTS chat_sessions (conversation TEXT PRIMARY KEY, closed_at REAL, reason TEXT)')
        self.db.commit()
        self.task = None
        self.state = {'phase': 'idle', 'message': '궁금한 점이나 부탁할 일을 말씀해 주세요.'}
        self.lock = asyncio.Lock()
        self.ai.progress = self.update
        self.ai.partial_reply = self.partial_reply
        self.ai.retire_review = self.retire_current_review

    def retire_current_review(self):
        active = context.get()
        if (not self.busy or not active.get('conversation_id') or
                any(active.get(k) != self.state.get(k) for k in ('conversation_id','request_key'))):
            return
        conversation = active['conversation_id']
        plan = self.preview(conversation)
        if plan and not plan.get('mission_id') and plan.get('approval') in ('destination_pending','pending'):
            plan['approval'] = 'revision_requested'
            self.save_plan(conversation,plan)

    @property
    def busy(self):
        return self.task is not None and not self.task.done()

    def message(self, conversation, role, text, mission=None, generated=False, report=None):
        if role=='assistant' and getattr(self.ai,'model_dialogue',False) and not generated:
            role='system'
        if role=='assistant' and not generated:
            from .voice import speak
            text=speak(text)
        message_id=uuid.uuid4().hex
        with self.db:
            self.db.execute('INSERT INTO chat_messages VALUES (?,?,?,?,?,?)',
                            (message_id, conversation, role, text, time.time(), mission))
            if report is not None:
                self.db.execute('INSERT INTO chat_analysis_reports VALUES (?,?)',
                                (message_id, json.dumps(report, ensure_ascii=False)))
        record(self, 'chat_message', conversation_id=conversation, role=role,
               text=text, mission_id=mission)
        return message_id

    def history(self, conversation):
        return self.message_page(conversation)['messages']

    def missions(self, conversation):
        # Look up the conversation's mission IDs once, including links from
        # older message pages. Departure and arrival can link to the same ID.
        rows = self.db.execute('''SELECT body FROM missions WHERE id IN
            (SELECT mission FROM chat_messages WHERE conversation=? AND mission IS NOT NULL)
            ORDER BY rowid DESC''', (conversation,))
        return [json.loads(row[0]) for row in rows]

    def message_page(self, conversation, before=None):
        boundary = ''
        values = [conversation]
        if before:
            row = self.db.execute('SELECT rowid FROM chat_messages WHERE id=? AND conversation=?', (before, conversation)).fetchone()
            if not row:raise ValueError('이 대화의 메시지를 찾지 못했어요.')
            boundary = ' AND m.rowid<?';values.append(row[0])
        rows = self.db.execute('''SELECT m.id, m.role, m.text, m.created, m.mission, r.body
                                  FROM chat_messages m LEFT JOIN chat_analysis_reports r ON r.message_id=m.id
                                  WHERE m.conversation=?''' + boundary + ' ORDER BY m.rowid DESC LIMIT 81', values).fetchall()
        more = len(rows)>80;rows=rows[:80]
        messages = []
        for message_id, role, text, created, mission, report in reversed(rows):
            message = dict(id=message_id, role=role, text=text, created_at=created, mission_id=mission)
            if report is not None:
                message['analysis_report'] = json.loads(report)
            messages.append(message)
        return {'messages':messages,'next_before':messages[0]['id'] if more else None}

    def threads(self, offset=0, limit=40):
        # Derived from persisted messages, so existing conversations need no
        # destructive migration and empty drafts do not clutter the archive.
        rows=self.db.execute('''SELECT t.conversation, first.text, last.text,
            t.created, t.updated, t.count FROM
            (SELECT conversation, MIN(CASE WHEN role='user' THEN rowid END) first_id,
             MAX(rowid) last_id, MIN(created) created, MAX(created) updated, COUNT(*) count
             FROM chat_messages GROUP BY conversation HAVING first_id IS NOT NULL) t
            JOIN chat_messages first ON first.rowid=t.first_id
            JOIN chat_messages last ON last.rowid=t.last_id
            ORDER BY t.last_id DESC LIMIT ? OFFSET ?''',(limit+1,offset)).fetchall()
        return {'conversations':[dict(id=r[0],title=' '.join(r[1].split())[:80],
                excerpt=' '.join(r[2].split())[:160],created_at=r[3],updated_at=r[4],message_count=r[5])
                for r in rows[:limit]],'next_offset':offset+limit if len(rows)>limit else None}

    def thread(self, conversation):
        first=self.db.execute("SELECT text,created FROM chat_messages WHERE conversation=? AND role='user' ORDER BY rowid LIMIT 1",(conversation,)).fetchone()
        if not first:return None
        updated=self.db.execute('SELECT MAX(created) FROM chat_messages WHERE conversation=?',(conversation,)).fetchone()[0]
        closed=self.db.execute('SELECT closed_at,reason FROM chat_sessions WHERE conversation=?',(conversation,)).fetchone()
        return {'id':conversation,'title':' '.join(first[0].split())[:80],'created_at':first[1],
                'updated_at':updated,'closed_at':closed[0] if closed else None,'close_reason':closed[1] if closed else None}

    def thread_state(self, conversation):
        if self.state.get('conversation_id') == conversation:
            return {'state': self.state, 'busy': self.busy}
        saved = self.db.execute('SELECT body FROM chat_states WHERE conversation=?',(conversation,)).fetchone()
        if saved:
            return {'state':json.loads(saved[0]), 'busy':False}
        row = self.db.execute(
            'SELECT key,state FROM chat_requests WHERE conversation=? ORDER BY rowid DESC LIMIT 1',
            (conversation,)).fetchone()
        state = {'phase': 'idle', 'conversation_id': conversation}
        if row:
            state.update(request_key=row[0], phase=row[1])
        return {'state': state, 'busy': False}

    def begin_operation(self, conversation, key, plan_operation=None):
        self.state = {'conversation_id': conversation, 'request_key': key,
                      'operation_id': uuid.uuid4().hex, 'started_at': time.time()}
        if plan_operation:
            self.state.update(plan_request_key=key, plan_operation=plan_operation)
        self.persist_state('running')

    def persist_state(self, phase):
        self.db.execute('INSERT OR REPLACE INTO chat_states VALUES (?,?,?)',
                        (self.state['conversation_id'], phase, json.dumps(self.state,ensure_ascii=False)))
        self.db.commit()

    def session_has_pending_work(self, conversation):
        plan=self.preview(conversation)
        return bool(self.manager.active or self.manager.bridge.state.get('external_goal') or
            (self.runtime and self.runtime.task and not self.runtime.task.done()) or self.clarification(conversation) or
            (plan and not plan.get('mission_id') and plan.get('approval') in ('destination_pending','destination_confirmed','pending','revision_requested','approved')))

    def finish_session(self, conversation, reason):
        self.db.execute('INSERT OR REPLACE INTO chat_sessions VALUES (?,?,?)',(conversation,time.time(),reason))
        self.db.commit()

    def expire_session(self, conversation):
        thread=self.thread(conversation)
        if not thread or self.busy or self.session_has_pending_work(conversation):return {'closed':False}
        if thread['closed_at']:return {'closed':True}
        if time.time()-thread['updated_at']<1800:return {'closed':False}
        self.finish_session(conversation,'idle')
        return {'closed':True}

    def update(self, phase, message):
        changed = self.state.get('phase') != phase or self.state.get('message') != message
        self.state = {**self.state, 'phase': phase, 'message': message}
        terminal = phase in ('completed','failed','canceled','interrupted','analysis_failed','succeeded')
        if terminal or phase == 'canceling':
            self.state.pop('draft_reply', None)
        if terminal and self.state.get('conversation_id'):
            self.persist_state(phase)
        if changed:
            record(self, 'request_phase', phase=phase, message=message)

    def partial_reply(self, text):
        if self.busy and self.state.get('phase') not in ('canceling','failed','canceled'):
            self.state.update(draft_reply=text)

    def continuing_plan(self, conversation, request_key, operation):
        return (self.busy and self.state.get('conversation_id') == conversation
                and self.state.get('plan_request_key') == request_key
                and self.state.get('plan_operation') == operation)

    def settle_approval(self, conversation, plan):
        # The mission and plan are persisted separately. A crash or a
        # cancellation between writes must not authorize a second execution.
        row = self.db.execute('SELECT id FROM missions WHERE request_key=?',
                              (plan['request_key']+'-execute',)).fetchone()
        if row:
            plan['mission_id'] = row[0]
            if not self.db.execute('SELECT 1 FROM chat_messages WHERE conversation=? AND mission=?',
                                   (conversation, row[0])).fetchone():
                self.message(conversation, 'system', '주행 요청 기록을 복구했습니다. 임무의 최종 상태를 확인해 주세요.', row[0])
        else:
            plan['approval'] = 'pending'
        self.save_plan(conversation, plan)

    def preview(self, conversation):
        row=self.db.execute('SELECT body FROM plan_previews WHERE conversation=?',(conversation,)).fetchone()
        plan=json.loads(row[0]) if row else None
        if plan:
            plan.pop('location_unverified', None)  # A presentation flag, not saved authority.
        owned = self.busy and self.state.get('conversation_id') == conversation
        if plan and plan.get('approval')=='approved' and not plan.get('mission_id') and not owned:
            self.settle_approval(conversation, plan)
        if plan and plan.get('approval')=='destination_confirmed' and not owned:
            # An interrupted route worker cannot keep the confirmation UI busy
            # forever after a web restart. Retain the exact destination.
            plan['approval']='destination_pending'
            plan['route']={'status':'failed','legs':[],
                           'message':'경로 계산이 중단됐어요. 같은 목적지로 다시 계산할 수 있어요.','static_only':True}
            self.save_plan(conversation,plan)
        if (plan and not plan.get('mission_id')
                and plan.get('start_source') == 'live' and plan.get('start')
                and plan.get('route', {}).get('legs')):
            from .location_readiness import position_known
            state = self.manager.bridge.state
            current, old = state.get('pose'), plan['start']
            moved = current and (math.hypot(current['x']-old['x'], current['y']-old['y']) > .5
                or abs(math.atan2(math.sin(current['yaw']-old['yaw']), math.cos(current['yaw']-old['yaw']))) > .15)
            if not position_known(state):
                # Keep the previously reviewed stops available for an explicit
                # preparation request. Presentation must hide the old origin;
                # execution still waits for readiness and recomputes the route.
                plan['location_unverified'] = True
            elif moved:
                if owned:
                    plan['location_unverified'] = True
                else:
                    self.invalidate_origin(conversation, plan)
        # Previous offline/operator origins are not rover locations. Retain the
        # destinations, but retire these routes when opening an older thread.
        if plan and not plan.get('mission_id') and plan.get('start_source') in ('recorded','operator'):
            plan.update(start=None,start_source='unknown',start_node_id=None,approval='revision_requested')
            plan['route']={'status':'waiting_for_location','legs':[],
                'message':'로버의 현재 위치에서 경로를 다시 계산해야 해요. 위치 연결 후 다시 요청해 주세요.','static_only':True}
            self.save_plan(conversation,plan)
        return plan

    def invalidate_origin(self, conversation, plan):
        if plan.get('decision',{}).get('task') in ('photograph','inspect') and plan['plan'].get('source')!='model_map_region':
            from .plan_preview import destination_only
            plan['plan']=destination_only(plan['plan'],plan['plan'].get('photo_quantity'))
        plan.update(start=None, start_source='unknown', start_node_id=None, approval='destination_pending')
        plan['route']={'status':'waiting_for_location','legs':[], 'static_only':True,
            'message':'출발 위치를 다시 확인해야 해요. 목적지는 유지했습니다. 현재 위치 확인 후 같은 목적지로 경로를 다시 계산해 주세요.'}
        self.save_plan(conversation, plan)

    def reaffirm_destination(self, conversation, key, text, previous, visible, places, interpreted):
        """Bind a correction of the last answer to the destination already on its card."""
        from .place_clarification import affirms_place

        plan = visible['preview']
        if not plan or plan.get('mission_id') or visible['clarification'] or not previous:
            return False
        revised = plan['approval'] == 'revision_requested'
        offer = plan.get('revision_message_id' if revised else 'approval_message_id')
        if previous != offer or (not revised and (
                plan['approval'] != 'destination_pending' or interpreted['task'] != 'clarify')):
            return False
        target_ids = {plan['decision'].get('place_id'), plan['plan'].get('target_id')}
        names = {plan['plan']['target_name']}
        for place in places:
            if place.id in target_ids:
                names.update((place.name, *place.aliases))
        if not affirms_place(text, names, allow_bare=revised):
            return False
        # Re-read signatures after inference. Map edits can arrive while the
        # model is running. An old card cannot create a new approval.
        current = self.map_view(conversation)
        fresh = current['preview']
        if (current['clarification'] or not fresh or fresh.get('mission_id')
                or fresh['request_key'] != plan['request_key'] or self.review_id(fresh) != self.review_id(plan)
                or (revised and fresh.get('revision_message_id') != previous)):
            self.message(conversation, 'system', current['map_notice'] or
                         '확인 중인 위치가 변경됐어요. 최신 지도에서 목적지를 다시 확인해 주세요.')
            return True
        fresh.pop('review_id', None)
        fresh.pop('revision_message_id', None)
        fresh.update(request_key=key, approval='destination_pending', execution_allowed=False,
                     route={'status':'awaiting_destination','legs':[],'static_only':True,
                            'message':'목적지 확인 후 경로를 계산합니다.'})
        body = fresh['plan']
        from .local_dialogue import edit_review_question
        review = edit_review_question([interpreted['reply']], body['target_name'], target_ids,
                                      places, fresh['decision']['task'], {})
        message = review or f"앞서 표시한 {body['target_name']} 위치를 다시 보여드릴게요. 이곳으로 경로를 계산할까요?"
        fresh['approval_message_id'] = self.message(conversation, 'assistant', message, generated=bool(review))
        intent = {**(current['map_context'] or {}), 'id':key, 'task':fresh['decision']['task'],
                  'question':fresh['decision'].get('question') or fresh['request'],
                  'source_text':fresh['request'], 'map_fingerprint':body['map_fingerprint'],
                  'photo_quantity':body.get('photo_quantity')}
        self.db.execute('INSERT OR REPLACE INTO map_intents VALUES (?,?)',
                        (conversation, json.dumps(intent, ensure_ascii=False)))
        self.save_plan(conversation, fresh)
        return True

    def clarification(self,conversation,*,include_stale=False):
        row=self.db.execute('SELECT body FROM place_clarifications WHERE conversation=?',(conversation,)).fetchone()
        pending=json.loads(row[0]) if row else None
        return pending if pending and (include_stale or pending['map_fingerprint']==self.manager.catalog.fingerprint) else None

    def set_clarification(self,conversation,pending):
        if pending:self.db.execute('INSERT OR REPLACE INTO place_clarifications VALUES (?,?)',(conversation,json.dumps(pending,ensure_ascii=False)))
        else:self.db.execute('DELETE FROM place_clarifications WHERE conversation=?',(conversation,))
        self.db.commit()

    def remember_target(self,conversation,decision):
        if decision.get('place_id'):
            self.db.execute('INSERT OR REPLACE INTO conversation_targets VALUES (?,?)',(conversation,json.dumps(
                {'map_fingerprint':self.manager.catalog.fingerprint,'decision':decision},ensure_ascii=False)))
            self.db.commit()

    def target_context(self,conversation):
        row=self.db.execute('SELECT body FROM conversation_targets WHERE conversation=?',(conversation,)).fetchone()
        saved=json.loads(row[0]) if row else None
        if saved and saved['map_fingerprint']==self.manager.catalog.fingerprint:
            d=saved['decision'];place=next((p for p in self.manager.intent_places() if p.id==d['place_id']),None)
            if place:return {'role':'assistant','content':'사용자가 지정한 대상: '+place.name+'. 요청: '+d.get('question','')+'. 장소·요청의 대화 기록이며 이동·촬영 완료나 현장 관측 근거가 아닙니다.'}
        return None

    def map_context(self, conversation):
        return self.map_view(conversation)['map_context']

    def plan_display_current(self, result):
        plan=result.get('plan',{})
        return (plan.get('source') not in ('suggested_observation_area','model_map_region') or
                bool(plan.get('display_revision') and plan['display_revision']==self.manager.catalog.display.get('revision')))

    def map_view(self, conversation):
        pending = self.clarification(conversation, include_stale=True)
        plan = self.preview(conversation)
        catalog = self.manager.catalog
        notice = None
        if plan or pending:
            from .plan_preview import planning_signature
            signature = planning_signature(catalog)
            stale_plan = plan and (plan.get('plan', {}).get('map_fingerprint') != catalog.fingerprint
                                   or plan.get('signature') != signature or not self.plan_display_current(plan))
            stale_choice = pending and (pending.get('map_fingerprint') != catalog.fingerprint or pending.get('signature') != signature or
                (pending.get('inferred') and pending.get('display_revision') != catalog.display.get('revision')))
            if stale_plan or stale_choice:
                notice = '지도 또는 장소 정보가 바뀌어 이전 위치와 경로 표시를 닫았습니다. 현재 지도에서 목적지를 다시 확인해 주세요.'
                if stale_plan: plan = None
                if stale_choice: pending = None
            if plan and not plan.get('mission_id') and 'photo_quantity' not in plan.get('plan', {}):
                try:
                    reviewed_count(plan['decision']['task'], plan['plan'], plan.get('request', ''))
                except PhotoQuantityError as error:
                    plan = None
                    notice = str(error)
        intent = None if notice and not (plan or pending) else self._map_context(conversation, pending, plan)
        return {'preview':{**{k:v for k,v in plan.items() if k!='_resolved_region'},'review_id':self.review_id(plan)} if plan else None,
                'clarification':pending, 'map_context':intent, 'map_notice':notice}

    @staticmethod
    def review_id(plan):
        # Each replacement plan/route gets a fresh confirmation message. Old
        # stored plans without message IDs are bound to their reviewed data.
        message_id = plan.get('approval_message_id')
        if message_id:
            return message_id
        return hashlib.sha256(json.dumps([plan.get('plan'),plan.get('route')],
                              sort_keys=True,ensure_ascii=False).encode()).hexdigest()

    def validate_review(self, result, review_id):
        if review_id is not None and (not result or review_id != self.review_id(result)):
            raise RuntimeError('표시된 계획이 변경됐습니다. 최신 목적지와 경로를 다시 확인해 주세요.')

    def _map_context(self, conversation, pending, plan):
        if pending and pending.get('task') in ('inspect','photograph','navigate'):
            intent = {'id':pending['id'],'task':pending['task'],'question':pending['request'],
                      'source_text':pending['request'],'map_fingerprint':pending['map_fingerprint']}
            if 'photo_quantity' in pending:
                intent['photo_quantity'] = pending['photo_quantity']
            return intent
        row=self.db.execute('SELECT body FROM map_intents WHERE conversation=?',(conversation,)).fetchone()
        intent=json.loads(row[0]) if row else None
        if intent and intent['map_fingerprint']==self.manager.catalog.fingerprint:return intent
        if plan and not plan.get('mission_id') and plan.get('decision',{}).get('task') in ('navigate','inspect','photograph') and plan['plan']['map_fingerprint']==self.manager.catalog.fingerprint:
            return {'id':plan['request_key'],'task':plan['decision']['task'],
                    'question':plan['decision'].get('question') or plan['request'], 'photo_quantity':plan['plan'].get('photo_quantity'),
                    'map_fingerprint':plan['plan']['map_fingerprint']}
        return None

    def recover_selected_inspection(self, conversation, intent, history):
        """Recover a place-only objective on an existing, explicitly selected map choice."""
        if not intent or intent.get('task') != 'inspect':
            return None
        request, marker, name = intent.get('question', '').rpartition(' · 확인 대상: ')
        if not marker:
            return None
        from .place_clarification import choice_objective
        row = self.db.execute('SELECT payload FROM chat_requests WHERE conversation=? AND key=?',
                              (conversation, intent['id'])).fetchone()
        payload = json.loads(row[0]) if row else {}
        selected_id = (payload.get('choice') or {}).get('choice_id')
        last_user = next((i for i in reversed(range(len(history))) if history[i]['role']=='user'), None)
        if not selected_id or last_user is None or history[last_user]['content'] != payload.get('text'):
            return None
        place = next((p for p in self.manager.intent_places() if p.id == selected_id and p.name == name), None)
        if not place:
            return None
        objective = choice_objective(self.manager, request, 'inspect', {'id':place.id,'name':name}, history[:last_user])
        if objective == request:
            return None
        return {'task':'inspect','place_id':place.id,'category':'','nearest':False,'question':objective,
                'source_text':objective,'photo_quantity':intent.get('photo_quantity') or requested_quantity('inspect',objective),'reply':''}

    def map_decision(self, conversation, point, *, after_submit=False):
        from .map_target import MapTargetInput,scope_question
        validated=MapTargetInput.model_validate(point)
        point=validated.model_dump()
        geometry=validated.geometry()
        current=self.map_context(conversation)
        if not current or current['id']!=point['context_id'] or current['map_fingerprint']!=point['map_fingerprint']:
            raise ValueError('확인할 요청이나 지도가 바뀌었어요. 지금 대화에서 다시 표시해 주세요.')
        if ' · 확인 대상: ' in current['question']:
            messages = self.history(conversation)
            prior = messages[:-1] if after_submit else messages
            recovered = self.recover_selected_inspection(conversation,current,
                [{'role':m['role'],'content':m['text']} for m in prior])
            if recovered:
                current = {**current, 'question':recovered['question'], 'source_text':recovered['source_text'],
                           'photo_quantity':recovered['photo_quantity']}
        if current.get('selection_kind')=='rectangle' and validated.kind!='rectangle':
            raise ValueError('여러 지점을 살펴볼 범위는 지도에 영역으로 표시해 주세요. 한 지점만 확인하려면 새 요청으로 알려주세요.')
        previous=self.preview(conversation)
        reference=None
        if previous and previous.get('request_key')==current['id'] and previous['plan']['map_fingerprint']==self.manager.catalog.fingerprint:
            reference=previous['decision'].get('heading_reference')
            if reference is None and previous['plan'].get('samples') and previous['plan'].get('source') not in ('user_map_target','user_destination'):
                reference={'samples':previous['plan']['samples'],
                    'references':previous['plan'].get('observation_task',{}).get('references',[]),
                    'name':previous['plan']['target_name']}
        quantity = current.get('photo_quantity')
        if 'photo_quantity' not in current:
            quantity = requested_quantity(current['task'], current['question'])
        return {'task':current['task'],'place_id':'map_target','nearest':False,'category':'','heading_reference':reference,
                'question':scope_question(current['question'],geometry), 'photo_quantity': quantity,
                'source_text':current.get('source_text') or current['question'],'map_target':geometry,'reply':''}

    def repeated_point_observation(self, conversation, direct):
        """Reuse a failed stationary observation's geometry while its live pose is available."""
        if not direct or direct.get('task') != 'inspect' or direct.get('nearest'):
            return None
        latest = self.map_view(conversation)['preview']
        if not latest or latest.get('approval') != 'approved' or not latest.get('mission_id'):
            return None
        plan = latest['plan']
        if (len(plan.get('stops', [])) != 1 or plan.get('capture_track') or plan.get('departure')
                or plan.get('travel_style') != 'viewpoints' or plan.get('capture_mode') == 'on_route'):
            return None
        previous = latest['decision']
        if any(direct.get(k) != previous.get(k) for k in ('place_id', 'task', 'question')):
            return None
        mission = next((m for m in self.manager.history() if m['id'] == latest['mission_id']), None)
        if mission and mission['state'] == 'failed' and not mission.get('photos') and not mission.get('cancel_unconfirmed'):
            return plan
        return None

    async def submit(self, text, key, conversation, direct=None, start=None, choice=None, map_target=None):
        async with self.lock:
            payload = json.dumps({'text': text, 'direct': direct, 'start':start,'choice':choice,'map_target':map_target}, sort_keys=True, ensure_ascii=False)
            existing = self.db.execute('SELECT conversation,payload,state FROM chat_requests WHERE key=?', (key,)).fetchone()
            if existing:
                if existing[:2] != (conversation, payload):
                    raise ValueError('같은 요청 ID에 다른 요청을 사용할 수 없습니다.')
                return {'accepted': True, 'request_key': key, 'state': existing[2]}
            from .offline_lock import ensure_no_discovery
            ensure_no_discovery()
            if self.busy or self.manager.active or self.manager.bridge.state.get('external_goal'):
                raise ValueError('진행 중인 임무를 완료하거나 취소한 뒤 다음 요청을 입력하세요.')
            if self.runtime and self.runtime.task and not self.runtime.task.done():
                # Model inference releases navigation resources. Never classify
                # text while preparation owns them, even for an acknowledgement.
                if getattr(self.ai,'model_dialogue',False):
                    raise ValueError('주행 준비가 진행 중입니다. 완료하거나 준비를 취소한 뒤 새 요청을 입력하세요.')
                from .semantic_vocabulary import compact
                pending=self.preview(conversation)
                confirming=(not direct and not choice and not map_target and pending
                    and pending.get('approval') in ('destination_pending','pending')
                    and compact(text).rstrip('.!~?') in ('네','예','응','맞아','맞아요','맞음','좋아','그래','ㅇㅇ','ㅇㅋ','오키',
                                                        '이대로가줘','이대로주행해줘','이경로로가줘','주행허가','출발해줘'))
                if not confirming:
                    raise ValueError('주행 준비가 진행 중입니다. 완료하거나 준비를 취소한 뒤 새 요청을 입력하세요.')
            if map_target:
                if choice or direct:raise ValueError('지도 표시와 후보 선택은 한 번에 하나씩 해 주세요.')
                self.map_decision(conversation,map_target)
            if choice:
                from .place_clarification import selection
                selection(self.clarification(conversation),text,choice)
            self.db.execute('INSERT INTO chat_requests VALUES (?,?,?,?)', (key, conversation, payload, 'accepted'))
            self.db.execute('DELETE FROM chat_sessions WHERE conversation=?',(conversation,))
            self.db.commit()
            message_id = self.message(conversation, 'user', text)
            self.begin_operation(conversation, key)
            self.update('interpreting', '요청을 해석하고 있습니다.')
            self.task = asyncio.create_task(self.run(text, key, conversation, direct, start, choice, map_target, message_id=message_id))
            await asyncio.sleep(0)
            return {'accepted': True, 'request_key': key}

    async def run(self, text, key, conversation, direct, start=None, choice=None, map_target=None, *, message_id):
        final = 'failed'
        pending_plan = None
        model_reply = None
        map_selection_kind = None
        reanalyzing_existing = False
        model_dialogue = bool(getattr(self.ai,'model_dialogue',False))
        token = context.set({'request_key': key, 'conversation_id': conversation})
        record(self, 'request_started', text=text, direct=direct,
               map_id=self.manager.catalog.map_id, map_fingerprint=self.manager.catalog.fingerprint,
               human_correctness='not_reviewed')
        try:
            if map_target:
                map_selection_kind=(self.map_context(conversation) or {}).get('selection_kind')
                direct=self.map_decision(conversation,map_target,after_submit=True)
                self.set_clarification(conversation,None)
            from .dialogue_grounding import ends_conversation
            if not direct and not choice and not getattr(self.ai,'model_dialogue',False) and ends_conversation(text):
                if self.session_has_pending_work(conversation):
                    self.message(conversation,'assistant','아직 확인 중인 계획이 있어요. 이 대화는 열어 둘게요. 다른 이야기는 위의 새 대화 버튼으로 시작할 수 있어요.')
                else:
                    self.message(conversation,'assistant','좋아요, 여기서 마무리할게요. 백경이는 기다리고 있을게요! 또 필요하면 불러주세요.')
                    self.finish_session(conversation,'farewell')
                final='completed'
                return
            from .place_clarification import selection,confirmed_decision,build_choices,question
            # The current user message is already persisted. Model context needs
            # only text and identities; archived photo reports belong to the UI.
            rows = self.db.execute(
                'SELECT id, role, text FROM chat_messages WHERE conversation=? '
                'AND rowid < (SELECT rowid FROM chat_messages WHERE id=?) ORDER BY rowid DESC LIMIT ?',
                (conversation, message_id, 12 if model_dialogue else 79)
            ).fetchall()
            messages = [dict(id=row[0], role=row[1], text=row[2]) for row in reversed(rows)]
            history = [{'role': 'user' if m['role']=='user' else 'assistant',
                        'content': ('[system event] ' if m['role']=='system' else '')+m['text']}
                       for m in messages[-12:]]
            if model_dialogue:
                visible = self.map_view(conversation)
                pending_choice = visible['clarification']
                pending_plan = visible['preview']
                if pending_plan:
                    pending_plan.pop('review_id', None)
            else:
                pending_choice=self.clarification(conversation)
                pending_plan=self.preview(conversation)
            if (pending_plan and not pending_plan.get('mission_id')
                    and not model_dialogue and not direct and not choice and origin_correction(text)):
                self.invalidate_origin(conversation, pending_plan)
                await self.manager.bridge.call('invalidate_position', timeout=6)
                self.message(conversation, 'assistant', '출발 위치가 다르다는 말씀이군요. 이전 경로를 지웠고 목적지는 그대로 유지했어요. 차량의 현재 위치를 다시 확인한 뒤 같은 목적지로 경로를 계산해 주세요.')
                final='completed'
                return
            # A number only identifies a currently displayed candidate. After
            # cancellation/new-session it cannot resurrect an old destination.
            if not model_dialogue and not pending_choice and not pending_plan and not direct and not choice:
                from .semantic_vocabulary import compact
                if re.match(r'^(?:아니)?(?:\d+번|첫번째|첫째|두번째|둘째|세번째|셋째|네번째|다섯번째)',compact(text)) and selection({'options':[]},text)=='ambiguous':
                    self.message(conversation,'assistant','지금 고를 후보가 없어요. 어느 장소를 말씀하시는지 이름이나 위치를 알려주시면 다시 찾아볼게요!')
                    final='completed'
                    return
            if not model_dialogue and pending_plan and not pending_plan.get('mission_id') and not pending_choice and not direct:
                from .semantic_vocabulary import compact
                answer=compact(text).rstrip('.!~?')
                if answer.startswith(('아니','틀렸','수정')) or '말고' in answer:
                    pending_plan['approval']='revision_requested';self.save_plan(conversation,pending_plan)
                previous=[m for m in messages if m['role']=='assistant']
                answering_offer=previous and previous[-1]['id']==pending_plan.get('approval_message_id')
                explicit=answer in ('이대로가줘','이대로주행해줘','이경로로가줘','주행허가','출발해줘')
                yes=answering_offer and answer in ('네','예','응','맞아','맞아요','맞음','좋아','그래','ㅇㅇ','ㅇㅋ','오키')
                if (yes or explicit) and pending_plan.get('approval')=='destination_pending':
                    result=self.validate_destination(conversation,pending_plan['request_key'])
                    self.state.update(plan_request_key=result['request_key'], plan_operation='route')
                    await self.run_route(conversation,result)
                    final=self.state['phase']
                    return
                if (yes or explicit) and pending_plan.get('approval')=='pending':
                    result=self.validate_execution(conversation,pending_plan['request_key'])
                    self.state.update(plan_request_key=result['request_key'], plan_operation='execute')
                    result['approval']='approved';self.save_plan(conversation,result)
                    await self.prepare_execution(conversation)
                    await self.review_changed_start(conversation,result)
                    final=await self.execute_result(conversation,result,result['request_key']+'-execute')
                    return
                if answer in ('아니','아니야','아니에요','아니요','아니오','아뇨','틀렸어','거기아니야','위치가달라'):
                    self.mark_revision(conversation,pending_plan)
                    final='completed'
                    return
            selected=selection(pending_choice,text,choice) if not direct and (choice or not model_dialogue) else None
            if selected in ('none','ambiguous'):
                if selected=='none':
                    self.set_clarification(conversation,None)
                    # Reject the candidate, not the requested task. Retain a
                    # map-selection context even for older pending records.
                    if pending_choice.get('task') in ('navigate','photograph','inspect'):
                        intent={'id':pending_choice['id'],'task':pending_choice['task'],
                                'question':pending_choice['request'],'photo_quantity':pending_choice.get('photo_quantity'),'map_fingerprint':pending_choice['map_fingerprint']}
                        self.db.execute('INSERT OR REPLACE INTO map_intents VALUES (?,?)',(conversation,json.dumps(intent,ensure_ascii=False)))
                        self.db.commit()
                canceled=selected=='none' and re.fullmatch(r'\s*(취소|그만)[.!\s]*',text)
                if canceled:
                    self.db.execute('DELETE FROM map_intents WHERE conversation=?',(conversation,))
                    self.db.execute('DELETE FROM plan_previews WHERE conversation=?',(conversation,))
                    self.db.execute('DELETE FROM conversation_targets WHERE conversation=?',(conversation,));self.db.commit()
                self.message(conversation,'assistant','알겠어요, 이 요청은 여기서 멈출게요. 다시 필요하면 불러주세요!' if canceled else
                             ('알겠어요, 이 후보들은 지울게요. 이동 요청은 유지할게요. 원하시는 도착점을 지도에 표시하거나 어느 쪽 입구인지 알려주세요.' if pending_choice.get('task')=='navigate' else
                              '알겠어요, 이 후보들은 지울게요. 요청하신 작업은 유지할게요. 원하시는 대상을 지도에 표시하거나 위치를 조금 더 알려주세요.') if selected=='none' else
                             '후보가 여러 곳이라 아직 하나를 고르지 못했어요. 지도에 표시된 번호로 알려주시겠어요?')
                final='completed'
                return
            from .dialogue_grounding import plan_refinement,parking_refinement,asks_observation_result
            refinement=(parking_refinement(pending_plan,text,self.manager.intent_places()) or plan_refinement(pending_plan,text,self.manager.intent_places())) if not getattr(self.ai,'model_dialogue',False) and not direct and not selected and pending_plan and pending_plan['plan']['map_fingerprint']==self.manager.catalog.fingerprint else None
            if direct:
                decision = {**direct, 'reply': '목적지로 이동할 준비를 시작하겠습니다.'}
            elif selected:
                decision=confirmed_decision(self.manager,pending_choice,selected,history)
                self.set_clarification(conversation,None)
            elif pending_plan and asks_observation_result(text) and not getattr(self.ai,'model_dialogue',False):
                decision={'task':'status','reply':''}
            elif refinement:
                decision=refinement
                self.set_clarification(conversation,None)
            else:
                from .semantic_vocabulary import annotate_building_codes
                building_codes = {}
                text = annotate_building_codes(text, self.manager.catalog.display.get('labels', []), resolved=building_codes)
                if re.search(r'거기|그곳|그쪽|그\s*(입구|시설|건물|벤치|주차장)|같은\s*곳',text):
                    context_target=self.target_context(conversation)
                    if context_target:history.append(context_target)
                pending=pending_plan
                if pending and pending['plan']['map_fingerprint']==self.manager.catalog.fingerprint and re.search(r'거기|그곳|그쪽|같은\s*곳|그\s*(입구|시설|건물|벤치)',text):
                    history.append({'role':'assistant','content':'마지막으로 계획한 대상: '+pending['plan']['target_name']+'. 이는 계획 기록이며 현재 현장 관측 결과가 아닙니다.'})
                places=self.manager.intent_places(text, history)
                if model_dialogue:
                    from .map_reasoning import intent_priors
                    known_ids={p.id for p in places}
                    places=[*places,*(p for p in intent_priors(self.manager,text,history) if p.id not in known_ids)]
                    if hasattr(self.ai,'map_proposal') and (self.manager.catalog.places or self.manager.catalog.display.get('labels')):
                        from .relative_location import description_target
                        places.append(description_target())
                if pending and not pending.get('mission_id') and pending.get('decision',{}).get('map_target'):
                    from types import SimpleNamespace
                    places=[*places,SimpleNamespace(id='map_target',name='지도에서 지정한 대상',
                        aliases=['표시한 지점','찍은 지점','지정한 지점'],category='landmark',
                        tasks=['navigate','photograph','inspect'],parent_id='',note='이 대화에서 사용자가 지도에 표시한 대상')]
                    history.append({'role':'assistant','content':'현재 확인 중인 대상은 map_target, 지도에서 지정한 대상입니다. 요청은 '+pending['decision']['question']+' 아직 이동·촬영한 결과가 아닙니다.'})
                if getattr(self.ai,'model_dialogue',False):
                    last_message_id=messages[-1]['id'] if messages else None
                    plan_offer=bool(last_message_id and pending and last_message_id==pending.get('approval_message_id'))
                    candidate_offer=bool(last_message_id and pending_choice and last_message_id==pending_choice.get('offer_message_id'))
                    from .conversation_facts import mission_facts, plan_facts, state_message
                    from .location_readiness import display_state
                    history.append(state_message('dialogue_state', plan_facts(
                        pending, pending_choice, building_codes, plan_offer or candidate_offer)))
                    records = self.manager.history(limit=1)
                    motion = display_state(self.manager.bridge.state).get('navigation', 'unknown')
                    history.append(state_message('runtime_state', mission_facts(
                        pending, self.missions(conversation), records[0] if records else None, motion)))
                recovered = None
                if model_dialogue and not pending_plan and not pending_choice:
                    recovered = self.recover_selected_inspection(conversation, visible['map_context'], history)
                    if recovered:
                        from .place_clarification import affirms_place
                        target = next((p for p in places if p.id == recovered['place_id']), None)
                        if target and affirms_place(text, (target.name, *target.aliases)):
                            history.append({'role':'assistant','content':'사용자가 앞서 선택한 대상과 원래 관찰 요청: '
                                            +recovered['question']+'. 아직 도착하거나 확인한 결과는 없습니다.'})
                        else:
                            recovered = None
                decision = await self.ai.interpret(text, places, history=history)
                if model_dialogue and not candidate_offer and not recovered and not decision.get('_candidate_ids'):
                    from .relative_location import ground_relative_target
                    decision = ground_relative_target(decision,text,places,self.manager.catalog)
                if model_dialogue and candidate_offer and decision['task'] in ('navigate','inspect','photograph'):
                    # A complete answer naming a current option fills the missing place.
                    # A new objective (including movement-only) does not match selection().
                    stated = selection(pending_choice, text)
                    option = next((item for item in pending_choice['options'] if item['id']==stated), None)
                    if option:
                        decision = {'task':'select_candidate','selection':option['number'],'reply':''}
                if model_dialogue and self.reaffirm_destination(
                        conversation, key, text, last_message_id, visible, places, decision):
                    final = 'completed'
                    return
                if recovered:
                    decision = recovered
                from .map_reasoning import propose
                map_request = decision
                if model_dialogue and decision['task']=='clarify':
                    requested_task=decision.get('requested_task')
                    if not requested_task and decision.get('place_id'):
                        if plan_offer and decision['place_id']==pending['decision'].get('place_id'):
                            requested_task=pending['decision']['task']
                        elif candidate_offer and any(option['id']==decision['place_id'] for option in pending_choice['options']):
                            requested_task=pending_choice.get('task')
                    if requested_task in ('navigate','photograph','inspect'):
                        map_request={**decision,'task':requested_task}
                if model_dialogue and pending_plan and map_request['task'] in ('navigate','photograph','inspect'):
                    self.retire_current_review()
                quantity = requested_quantity(map_request['task'], text)
                if (not quantity and map_request['task'] in ('photograph','inspect') and model_dialogue
                        and pending_plan and not pending_plan.get('mission_id')
                        and (plan_offer or (pending_plan.get('approval')=='revision_requested'
                                           and last_message_id==pending_plan.get('revision_message_id')))
                        and pending_plan['decision']['task']==map_request['task']):
                    # A destination change replaces the current review. Keep
                    # its explicit exposure count until the user changes it.
                    quantity = pending_plan['plan'].get('photo_quantity')
                if quantity:
                    map_request['photo_quantity'] = quantity
                proposal = (None if recovered or decision.get('_candidate_ids') else
                            await propose(self.manager, self.ai, text, history,
                                          decision=map_request if model_dialogue else None))
                if proposal:
                    if (model_dialogue and not proposal.get('reply') and len(proposal['options']) == 1
                            and proposal['options'][0].get('anchor_id') == map_request.get('place_id')):
                        from .reply_evidence import destination_review_sentence, reply_issue
                        review = destination_review_sentence(map_request.get('reply',''))
                        if review and not reply_issue(review,proposal['task'],{}):
                            proposal['reply'] = review
                    proposal['photo_quantity'] = quantity
                    self.set_clarification(conversation, proposal)
                    self.db.execute('DELETE FROM plan_previews WHERE conversation=?',(conversation,))
                    intent={'id':key,'task':proposal['task'],'question':text, 'photo_quantity':quantity,
                            'map_fingerprint':self.manager.catalog.fingerprint}
                    self.db.execute('INSERT OR REPLACE INTO map_intents VALUES (?,?)',(conversation,json.dumps(intent,ensure_ascii=False)))
                    self.db.commit()
                    proposal['offer_message_id']=self.message(conversation, 'assistant', question(proposal),
                                                             generated=bool(proposal.get('reply')))
                    self.set_clarification(conversation,proposal)
                    record(self,'map_destination_proposed',options=proposal['options'],reply=proposal['reply'])
                    final='completed'
                    return
                if model_dialogue:
                    model_reply=None if recovered else decision['reply'] or None
                    control=decision['task']
                    if ((control=='select_candidate' and not candidate_offer) or
                            (control=='confirm_destination' and (not plan_offer or pending_plan.get('approval')!='destination_pending'
                                                                or pending_plan.get('mission_id')))):
                        self.message(conversation,'system','현재 확인 중인 제안에 연결되지 않아 선택을 적용하지 않았습니다. 지도에 표시된 현재 제안을 확인해 주세요.')
                        final='completed'
                        return
                    if control=='select_candidate':
                        number=decision.get('selection')
                        option=next((item for item in (pending_choice or {}).get('options',[])
                                     if type(number) is int and item['number']==number),None)
                        stated = selection(pending_choice, text)
                        if not option or (stated is not None and stated != option['id']):
                            notice = ('현재 지도에 해당 번호의 후보가 없습니다.' if not option else
                                      '말씀하신 장소를 표시된 후보 하나로 확인하지 못했어요.')
                            pending_choice['offer_message_id'] = self.message(
                                conversation, 'system', notice + ' 지도에서 원하는 후보를 누르거나 번호를 다시 알려주세요.')
                            self.set_clarification(conversation, pending_choice)
                            final='completed'
                            return
                        selected=option['id']
                        decision=confirmed_decision(self.manager,pending_choice,selected,history)
                        if model_reply:
                            decision['reply']=model_reply
                        self.set_clarification(conversation,None)
                    elif control in ('confirm_destination','approve_drive','revise_plan','correct_origin'):
                        actionable=pending_plan and not pending_plan.get('mission_id')
                        if control=='confirm_destination' and actionable and pending_plan.get('approval')=='destination_pending':
                            result=self.validate_destination(conversation,pending_plan['request_key'])
                            self.message(conversation,'assistant',model_reply,generated=True)
                            self.state.update(plan_request_key=result['request_key'],plan_operation='route')
                            await self.run_route(conversation,result)
                            final=self.state['phase']
                            return
                        if control=='approve_drive':
                            # A model interpretation is not an authorization
                            # transaction. Only execute_plan binds the user's
                            # explicit UI approval to the current request, map
                            # signature and reviewed route before execution.
                            self.message(conversation,'assistant',model_reply,generated=True)
                            self.message(conversation,'system',
                                '실제 출발은 지도에 표시된 최신 경로를 확인한 뒤 주행 허가 버튼으로 승인해 주세요. '
                                '이 대화 응답으로 차량을 출발시키지는 않았어요.')
                            record(self,'model_drive_approval_deferred',
                                   plan_request_key=pending_plan.get('request_key') if pending_plan else None,
                                   approval=pending_plan.get('approval') if pending_plan else None)
                            final='completed'
                            return
                        if control=='revise_plan':
                            if actionable:
                                pending_plan['approval']='revision_requested'
                                self.save_plan(conversation,pending_plan)
                            if pending_choice:
                                self.set_clarification(conversation,None)
                        elif control=='correct_origin' and actionable and (
                                pending_plan.get('start') and pending_plan.get('start_source')=='live'
                                and not pending_plan.get('location_unverified')):
                            self.invalidate_origin(conversation,pending_plan)
                            await self.manager.bridge.call('invalidate_position',timeout=6)
                        elif control=='correct_origin':
                            self.message(conversation,'system','현재 지도에서 확인된 출발 위치가 없어 위치 정정을 적용하지 않았습니다.')
                            final='completed'
                            return
                        # An unavailable/stale control never becomes a new
                        # physical task. State checks remain independent of wording.
                        notice = self.message(conversation,'assistant',model_reply,generated=True)
                        if control == 'revise_plan' and actionable:
                            pending_plan['revision_message_id'] = notice
                            self.save_plan(conversation,pending_plan)
                        final='completed'
                        return
                if decision.get('place_id')=='map_target' and not selected:
                    if not pending or pending.get('mission_id') or not pending.get('decision',{}).get('map_target'):
                        raise ValueError('지도에서 살펴볼 대상을 다시 표시해 주세요.')
                    decision['map_target']=pending['decision']['map_target']
                    decision['heading_reference']=pending['decision'].get('heading_reference')
                    from .map_target import scope_question
                    decision['question']=scope_question(decision.get('question') or text,decision['map_target']) 
                if decision['task'] not in ('chat','status','clarify') or (
                        not model_dialogue and re.search(r'언제|역사|설립|누구|날씨|검색',text)):
                    self.set_clarification(conversation,None)
            record(self, 'request_decision', decision=decision)
            intent_task=decision['task']
            intent_question=decision.get('question') or text
            if intent_task=='clarify' and model_dialogue:
                intent_task=map_request['task'] if map_request['task']!='clarify' else None
                if decision.get('_candidate_ids'):
                    intent_question = text  # Keep the user's full objective through location selection.
            elif intent_task=='clarify':
                from .dialogue_grounding import physical_task,previous_request
                previous=previous_request(history)
                intent_task=physical_task(text) or (previous[0] if previous else None)
                intent_question=text if physical_task(text) else previous[1] if previous else text
            quantity = None
            if intent_task in ('photograph','inspect'):
                inherited = decision.get('photo_quantity')
                if selected and pending_choice:
                    inherited = pending_choice.get('photo_quantity') or inherited
                    if inherited is None and 'photo_quantity' not in pending_choice:
                        inherited = requested_quantity(intent_task, pending_choice['request'])
                if direct and not map_target:
                    inherited = requested_quantity(intent_task, direct.get('question'))
                quantity = requested_quantity(intent_task, text) or inherited
                decision['photo_quantity'] = quantity
            if intent_task in ('inspect','photograph','navigate'):
                if decision['task']=='clarify' and pending_plan and not pending_plan.get('mission_id'):
                    pending_plan['approval']='revision_requested';self.save_plan(conversation,pending_plan)
                intent={'id':key,'task':intent_task,'question':intent_question,'source_text':decision.get('source_text') or text,
                        'photo_quantity':quantity,'map_fingerprint':self.manager.catalog.fingerprint}
                if map_selection_kind:
                    intent['selection_kind']=map_selection_kind
                self.db.execute('INSERT OR REPLACE INTO map_intents VALUES (?,?)',(conversation,json.dumps(intent,ensure_ascii=False)))
                self.db.commit()
            if decision['task']=='cancel':
                self.db.execute('DELETE FROM map_intents WHERE conversation=?',(conversation,));self.db.commit()
            if decision['task'] in ('navigate','inspect','photograph','locate'):
                self.remember_target(conversation,decision)
            if decision['task'] in ('chat', 'status', 'clarify', 'locate', 'cancel'):
                if decision['task']=='clarify':
                    pending=build_choices(self.manager,intent_question if model_dialogue else text,history,
                                          candidate_ids=decision.get('_candidate_ids'),
                                          action=intent_task,model_decision=model_dialogue)
                    if pending:
                        pending['photo_quantity'] = quantity
                        if (model_dialogue and intent_task=='inspect' and pending_plan and not pending_plan.get('mission_id')
                                and pending_plan['decision']['task']=='inspect'
                                and last_message_id and (plan_offer or last_message_id==pending_plan.get('revision_message_id'))):
                            pending['reviewed_objective'] = pending_plan['decision'].get('question') or pending_plan['request']
                    if model_dialogue and decision.get('_candidate_ids'):
                        if not pending or [p['id'] for p in pending['options']] != decision['_candidate_ids']:
                            raise ValueError('대화 중 지도 후보가 바뀌었어요. 현재 지도에서 다시 조회해 주세요.')
                        pending['reply'] = decision['reply']
                    elif pending and model_dialogue:
                        # Only a question about the presented choices belongs on
                        # this card. An asserted equivalence or action can turn
                        # an unresolved location into an apparent commitment.
                        from .reply_evidence import reply_issue
                        chooser = next((sentence.strip() for sentence in re.findall(
                            r'[^.!?。！？\n]+[?？]', decision['reply'])
                            if re.search(r'어느|어떤|어디|몇\s*번|몇\s*번째', sentence)
                            and not reply_issue(sentence, 'clarify', {})), '')
                        if chooser:
                            pending['reply'] = chooser
                        else:
                            model_reply = None
                    if pending or intent_task or not model_dialogue:
                        self.set_clarification(conversation,pending)
                    if pending:
                        self.db.execute('DELETE FROM plan_previews WHERE conversation=?',(conversation,));self.db.commit()
                    reply=question(pending) if pending else decision['reply']
                    if (not pending and model_dialogue and intent_task and
                            not re.search(r'[?？]|알려\s*주|골라\s*주|표시해\s*주|말씀해\s*주', reply)):
                        reply = '지도에서 어느 장소를 살펴볼까요? 이름을 알려주시거나 위치를 표시해 주세요.'
                        model_reply = None
                elif decision['task'] == 'status':
                    records = self.manager.history(limit=1)
                    if records:
                        last = records[0]
                        reply = '가장 최근 임무 기록입니다. '+last.get('place_name', '이동 요청')+': '+last['message']
                        if last.get('photos'):
                            reply += f" 저장된 사진은 {len(last['photos'])}장입니다."
                    else:
                        reply = '아직 수행한 임무 기록이 없습니다.'
                    pending=self.preview(conversation)
                    if pending and not pending.get('mission_id'):
                        reply='지금은 목적지와 경로만 계획한 상태예요. 아직 이동하거나 촬영하지 않아서 현장 상황은 모르겠어요.'
                        if pending['plan'].get('observation_task',{}).get('coverage_scope')=='verified_sections_only':
                            reply+=' 이 계획은 확인된 주차열 구간만 살펴보는 거라 주차장 전체의 빈자리를 판단할 수는 없어요.'
                    else:reply += ' 현재 새로 진행 중인 임무는 없습니다.'
                elif decision['task'] == 'cancel':
                    self.db.execute('DELETE FROM plan_previews WHERE conversation=?',(conversation,))
                    self.db.execute('DELETE FROM conversation_targets WHERE conversation=?',(conversation,))
                    self.db.commit()
                    reply = '알겠어요, 대기 중인 계획을 지웠어요. 이 계획으로 출발하지 않을게요.'
                else:
                    reply = decision['reply']
                if model_dialogue and decision['task'] != 'clarify':
                    reply=decision['reply']
                message_id=self.message(conversation, 'assistant', reply,
                             generated=model_reply is not None and not decision.get('_system_event'))
                if decision['task']=='clarify' and pending and model_dialogue:
                    pending['offer_message_id']=message_id
                    self.set_clarification(conversation,pending)
                final = 'completed'
                return
            if decision['task'] == 'analyze_last':
                reanalyzing_existing = True
                await self.analyze_last(conversation, text, decision.get('mission_id'))
                final = 'completed'
                return
            from .plan_preview import preview_plan
            # Keep the last valid plan as context until replacement geometry exists.
            # Revoking approval first prevents an old plan from executing on failure.
            if pending_plan and not pending_plan.get('mission_id'):
                pending_plan['approval']='revision_requested'
                self.save_plan(conversation,pending_plan)
            self.update('locating', '요청하신 목적지를 지도에 표시하고 있습니다.')
            result = await preview_plan(self.manager, decision, text, start,
                resolved_plan=self.repeated_point_observation(conversation, direct) if direct and not map_target else None,
                compute_route=False,
                before_static=self.reserve_planner_memory,
                on_plan=lambda result: self.save_plan(conversation, {**result, 'request_key': key}))
            result['request_key'] = key
            if result['plan'].get('source')=='suggested_observation_area':
                intent=self.map_context(conversation)
                if intent:
                    intent['selection_kind']='rectangle'
                    intent['question']=text
                    self.db.execute('INSERT OR REPLACE INTO map_intents VALUES (?,?)',
                                    (conversation,json.dumps(intent,ensure_ascii=False)))
                    self.db.commit()
            self.save_plan(conversation, result)
            comparison=result['decision'].get('nearest_comparison') if decision.get('nearest') else None
            if comparison:
                decision=result['decision']
                self.remember_target(conversation,decision)
                model_reply=None  # The model did not see the measured facility ranking.
            route = result['route']
            if selected and decision.get('inferred_destination'):
                # Selecting the proposed map pin already confirms destination
                # XY. Calculate its route once, then ask for driving permission.
                if model_reply is not None:
                    self.message(conversation,'assistant',model_reply,generated=True)
                else:
                    self.message(conversation,'assistant','확인해 주신 접근 지점은 그대로 두고 촬영 방향과 경로를 계산할게요. 출발 전에는 주행 허가를 받을게요.')
                await self.run_route(conversation, result)
                final = self.state['phase']
                return
            if decision.get('map_target') and not result['plan'].get('views_pending_location'):
                self.message(conversation,'assistant',
                    ('그려 주신 영역 중 갈 수 있고 카메라로 볼 수 있는 부분을 먼저 살펴보도록 계획했어요. 빠진 부분까지 확인했다고 답하지 않을게요.' if result['plan'].get('sample_coverage',1)<1 else '그려 주신 영역을 나눠 살펴볼 지점과 방향을 계산했어요. 범위는 다시 그리거나 말로 수정할 수 있어요.') if decision['map_target'].get('points') else
                    '찍어 주신 좌표를 도착점으로 정하고 바라볼 방향을 계산했어요. 위치는 옮기지 않았어요. 바꾸고 싶으면 지도에 다시 찍어 주세요.')
            if (model_dialogue and decision['task'] == 'navigate' and not pending_plan
                    and decision.get('_review_card_only') and not model_reply and not comparison
                    and hasattr(self.ai, 'review_destination')):
                model_reply = await self.ai.review_destination(text, result['plan']['target_name'])
                if model_reply:
                    decision['reply'] = model_reply
                    decision.pop('_review_card_only', None)
            from .plan_review_reply import review_reply
            reply, generated = review_reply(result['plan'], decision, (pending_plan or {}).get('plan'),
                                            refinement, comparison, model_reply)
            if reply:
                result['approval_message_id'] = self.message(
                    conversation, 'assistant', reply, generated=generated and not decision.get('_system_event'))
            else:
                result['approval_message_id'] = message_id
            self.save_plan(conversation,result)
            final='completed'
        except UnresolvedPlanEdit as error:
            notice=self.message(conversation,'system',str(error))
            if pending_plan and not pending_plan.get('mission_id'):
                pending_plan.update(approval='revision_requested',revision_message_id=notice)
                self.save_plan(conversation,pending_plan)
            final='completed'
        except NearestFacilityChoice as error:
            pending=error.pending
            pending['photo_quantity']=decision.get('photo_quantity')
            self.db.execute('DELETE FROM plan_previews WHERE conversation=?',(conversation,))
            self.db.execute('DELETE FROM conversation_targets WHERE conversation=?',(conversation,))
            message=self.message(conversation,'system',pending['comparison_notice'])
            pending['offer_message_id']=message
            self.set_clarification(conversation,pending if pending['options'] else None)
            final='completed'
        except PhotoQuantityError as error:
            current=self.preview(conversation)
            with self.db:
                if current and not current.get('mission_id'):
                    self.db.execute('DELETE FROM plan_previews WHERE conversation=?',(conversation,))
                self.db.execute('DELETE FROM place_clarifications WHERE conversation=?',(conversation,))
                self.db.execute('DELETE FROM map_intents WHERE conversation=?',(conversation,))
            self.message(conversation,'system',str(error))
            final='completed'
        except AmbiguousTarget as error:
            pending=build_choices(self.manager,decision.get('question') or text,history,error.candidate_ids,decision['task'],
                                  model_decision=model_dialogue)
            if pending:
                pending['photo_quantity']=decision.get('photo_quantity')
                pending['offer_message_id']=self.message(conversation,'assistant',question(pending))
            else:
                self.message(conversation,'assistant','후보가 여러 곳이라 하나를 정하기 어려워요. 어느 입구나 시설인지 조금 더 알려주시겠어요?')
            self.set_clarification(conversation,pending)
            final='completed'
        except UnlocatedEntrance as error:
            # This new physical request supersedes earlier candidate/approval
            # controls; its purpose survives when the user supplies a point.
            intent={'id':key,'task':error.task,'question':error.objective, 'photo_quantity':requested_quantity(error.task, text),
                    'source_text':error.objective,'target_name':error.target_name,'map_fingerprint':self.manager.catalog.fingerprint}
            if isinstance(error,EntranceAreaRequired):
                intent['selection_kind']='rectangle'
            with self.db:
                self.db.execute('DELETE FROM plan_previews WHERE conversation=?',(conversation,))
                self.db.execute('DELETE FROM place_clarifications WHERE conversation=?',(conversation,))
                self.db.execute('INSERT OR REPLACE INTO map_intents VALUES (?,?)',
                                (conversation,json.dumps(intent,ensure_ascii=False)))
            notice=(error.notice if isinstance(error,EntranceAreaRequired) else
                    f'{error.target_name}의 요청한 입구로 접근할 지점을 지도에서 확인할 수 없어요. 도착할 위치를 지도에 표시해 주세요.')
            self.message(conversation,'system',notice)
            record(self,'request_blocked',reason='entrance_area_required' if isinstance(error,EntranceAreaRequired) else 'unlocated_entrance',
                   target_id=error.target_id,question=error.objective)
            final='completed'
        except UnverifiedTarget as error:
            question=decision.get('question') or text
            from .dialogue_grounding import observation_objective
            purpose={'availability':'빈자리 확인','blockage':'통행 가능 여부 확인'}.get(observation_objective(question),'현장 확인')
            self.message(conversation,'assistant',f'{error.target_name}의 {purpose}이군요! '
                '그런데 이곳의 정확한 위치를 아직 확신할 수 없어서, 지금은 갈 곳과 길을 정하기 어려워요. '
                '원하시면 지도에서 살펴볼 대상을 직접 표시해 주세요. 아직 이동·촬영하지 않았어요. 지금 현장 상태도 모르겠어요.')
            record(self,'request_blocked',reason='unverified_geometry',target_id=error.target_id,question=question)
            final='completed'
        except asyncio.CancelledError:
            self.update('canceling', '추론·준비·임무를 정리하고 있습니다.')
            if self.manager.active:
                await self.manager.cancel()
            if self.manager.runner and not self.manager.runner.done():
                await asyncio.shield(self.manager.runner)
            self.message(conversation, 'assistant', '요청을 취소했습니다. 자동으로 다시 시작하지 않습니다.')
            pending=self.preview(conversation)
            if pending and pending.get('request_key')==key and pending['route']['status']=='planning':
                pending['route'].update(status='failed',message='경로 계산을 취소했습니다.')
                self.save_plan(conversation,pending)
            final = 'canceled'
        except Exception as error:
            record(self, 'request_error', error_type=type(error).__name__, message=str(error))
            pending=self.preview(conversation)
            if pending and pending.get('request_key')==key and pending['route']['status']=='planning':
                pending['route'].update(status='failed',message='경로 계산을 완료하지 못했습니다.')
                self.save_plan(conversation,pending)
            from .dialogue_grounding import planning_feedback
            from .relative_location import MapClarification
            from .thermal import ThermalLimit
            retained=self.preview(conversation)
            failed_analysis=None
            if reanalyzing_existing:
                failed_analysis=next((mission for mission in self.missions(conversation) if mission.get('photos')
                                      and (not decision.get('mission_id') or mission['id']==decision['mission_id'])),None)
                reason=str(error).strip() or '사진 분석 응답을 받지 못했어요.'
                preserved=('기존 사진 기록과 이전 분석 결과는 변경하지 않았어요.'
                           if failed_analysis and failed_analysis.get('result') else '기존 사진 기록은 변경하지 않았어요.')
                reply='저장 사진 재분석을 완료하지 못했어요. '+reason+' '+preserved
            elif isinstance(error, (MapClarification,ThermalLimit)):
                reply = str(error)
            elif model_dialogue and not direct and model_reply is None and self.state.get('phase') not in ('planning','locating'):
                from .ai import IntentValidationError
                from .edge_resources import NavigationTransitionError
                from .local_ai import LocalModelMemoryError
                reply=(str(error) if isinstance(error, (IntentValidationError, LocalModelMemoryError, NavigationTransitionError)) else
                       '요청 처리 상태 · 중단. 새 요청으로 다시 시도할 수 있어요.')
            elif retained and retained.get('request_key')!=key and retained.get('approval')=='revision_requested':
                reply=planning_feedback(error)+' 이전 위치와 경로는 남겨 두었고, 이 계획으로 출발하지 않아요.'
            else:
                reply=planning_feedback(error)
            self.message(conversation, 'system' if reanalyzing_existing else 'assistant', reply,
                         failed_analysis['id'] if failed_analysis else None)
            self.update('failed', reply)
        finally:
            if final in ('failed', 'canceled'):
                self.release_unstarted_approval(conversation)
            self.db.execute('UPDATE chat_requests SET state=? WHERE key=?', (final, key))
            self.db.commit()
            message = self.state.get('message') if final == 'failed' and self.state.get('phase') == 'failed' else None
            self.update(final, message or '다음 요청을 입력할 수 있습니다.')
            record(self, 'request_finished', state=final)
            context.reset(token)

    def save_plan(self, conversation, result):
        self.db.execute('INSERT OR REPLACE INTO plan_previews VALUES (?,?)',
                        (conversation, json.dumps(result, ensure_ascii=False)))
        self.db.commit()

    def validate_destination(self, conversation, request_key):
        result=self.preview(conversation)
        if not result or result['request_key']!=request_key or result.get('mission_id'):
            raise ValueError('목적지가 변경됐습니다. 최신 목적지를 확인해 주세요.')
        if result.get('approval')!='destination_pending':
            raise ValueError('현재 확인 중인 목적지가 아닙니다.')
        from .plan_preview import planning_signature
        if (result['plan']['map_fingerprint']!=self.manager.catalog.fingerprint
                or result.get('signature')!=planning_signature(self.manager.catalog) or not self.plan_display_current(result)):
            raise ValueError('지도나 목적지 정보가 변경됐습니다. 목적지를 다시 지정해 주세요.')
        if self.manager.active or self.manager.bridge.state.get('external_goal'):
            raise ValueError('진행 중인 임무를 먼저 완료하거나 취소해 주세요.')
        if not result['plan'].get('views_pending_location'):
            reviewed_count(result['decision']['task'], result['plan'], result.get('request', ''))
        return result

    async def replan_stopped_mission(self, conversation, request_key, review_id):
        from .offline_lock import ensure_no_discovery
        from .plan_preview import planning_signature
        async with self.lock:
            ensure_no_discovery()
            result = self.preview(conversation)
            if result and result.get('replanned_from_review') == review_id and result.get('replanned_from_key') == request_key:
                return {'accepted': True, 'request_key': result['request_key']}
            state = self.manager.bridge.state
            if self.busy or self.manager.active or state.get('external_goal') or state.get('navigation') in ('accepting','executing','canceling'):
                raise ValueError('진행 중인 주행이 종료된 후 새 경로를 계산할 수 있어요.')
            self.validate_review(result, review_id)
            if not result or result['request_key'] != request_key or not result.get('mission_id'):
                raise ValueError('다시 계산할 임무가 변경됐습니다.')
            previous = next((m for m in self.manager.history() if m['id'] == result['mission_id']), None)
            if not previous or previous['state'] not in ('canceled','failed') or previous.get('cancel_unconfirmed'):
                raise ValueError('정지가 확인된 임무의 경로만 다시 계산할 수 있어요.')
            if (result['signature'] != planning_signature(self.manager.catalog) or
                    result['plan']['map_fingerprint'] != self.manager.catalog.fingerprint or not self.plan_display_current(result)):
                raise ValueError('지도가 변경됐어요. 목적지를 다시 지정해 주세요.')
            result.pop('mission_id')
            result.pop('approval_message_id', None)
            key = uuid.uuid4().hex
            result.update(request_key=key, replanned_from_key=request_key, replanned_from_review=review_id,
                          approval='destination_confirmed', execution_allowed=False)
            self.begin_operation(conversation, key, 'route')
            self.message(conversation, 'user', '같은 목적지까지 현재 위치에서 경로를 다시 계산해 주세요.')
            self.update('planning','현재 위치에서 이전 목적지까지 새 경로를 계산하고 있어요.')
            self.task = asyncio.create_task(self.run_route(conversation, result))
            await asyncio.sleep(0)
            return {'accepted': True, 'request_key': key}

    async def confirm_destination(self, conversation, request_key, review_id=None):
        async with self.lock:
            if self.continuing_plan(conversation, request_key, 'route'):
                return {'accepted':True, 'in_progress':True}
            from .offline_lock import ensure_no_discovery
            ensure_no_discovery()
            if self.busy:
                raise ValueError('현재 요청을 처리하고 있습니다. 진행 상태를 확인해 주세요.')
            result=self.validate_destination(conversation,request_key)
            self.validate_review(result, review_id)
            self.message(conversation,'user','맞아요, 이 목적지로 경로를 계산해 주세요.')
            self.begin_operation(conversation, request_key, 'route')
            self.update('planning','확인한 목적지까지 경로를 계산하고 있습니다. 완료 후 주행 허가를 받을게요.')
            self.task=asyncio.create_task(self.run_route(conversation,result))
            await asyncio.sleep(0)  # Enter the worker's cancellation handler before releasing the admission lock.
            return {'accepted':True}

    async def wait_preparation(self):
        task=self.runtime.task
        if task:
            while not task.done():
                snapshot = self.runtime.snapshot() if hasattr(self.runtime, 'snapshot') else self.runtime.state
                self.update('preparing', snapshot.get('message', '출발 준비 중입니다.'))
                await asyncio.wait({task},timeout=.3)
            await asyncio.shield(task)

    async def finish_preparation_cancel(self):
        # A retry completes the old cancellation barrier before it creates a
        # new request. A delayed old arm must never overlap position recovery.
        pending = getattr(self.runtime, 'cancel_task', None)
        if pending and not pending.done():
            await asyncio.shield(pending)
        if self.runtime.state.get('phase') == 'cancel_failed':
            await self.runtime.cancel()
            if self.runtime.cancel_task:
                await asyncio.shield(self.runtime.cancel_task)

    async def prepare_route_location(self):
        from .location_readiness import location_ready
        state=self.manager.bridge.state
        from .runtime import needs_recovery
        if (not location_ready(state) or needs_recovery(state)) and self.runtime:
            await self.release_model()
            self.update('preparing','경로 계산에 필요한 센서·지도와 현재 위치를 확인하고 있습니다. 시동은 주행 허가 후 진행합니다.')
            await self.finish_preparation_cancel()
            await self.runtime.prepare(arm=False)
            await self.wait_preparation()
            if self.runtime.state.get('phase') not in ('localized','ready'):
                raise ValueError(self.runtime.state.get('message') or '현재 위치를 확인하지 못했습니다.')

    async def calculate_route(self, conversation, result):
        from .plan_preview import route_preview,planning_signature
        result['approval']='destination_confirmed'
        result['route']={'status':'planning','legs':[],'message':'확인한 목적지까지 경로 계산 중','static_only':True}
        self.save_plan(conversation,result)
        self.update('planning','확인한 목적지까지 경로를 계산하고 있습니다. 완료 후 주행 허가를 받을게요.')
        await self.prepare_route_location()
        if result['signature']!=planning_signature(self.manager.catalog) or not self.plan_display_current(result):
            raise ValueError('목적지 정보가 변경됐습니다. 다시 확인해 주세요.')
        self.update('planning','목적지 확인 완료 · 경로 계산 중입니다. 완료 후 주행 허가를 받을게요.')
        def extended_search():
            self.update('planning','기본 탐색에서 경로가 나오지 않아 같은 목적지까지 시간 제한 없이 계산하고 있습니다. 취소할 수 있어요.')
        await route_preview(self.manager,result,before_static=self.reserve_planner_memory,on_extended=extended_search,
                            restore_location=self.prepare_route_location if self.runtime else None)
        if result['route']['status']!='planned':
            raise ValueError(result['route']['message'])
        result['approval']='pending'
        reply=f"{result['plan']['target_name']}까지 경로를 지도에 표시했어요. 이 경로로 주행을 시작해도 될까요? 허가해 주시면 현재 준비 상태를 확인하고, 필요한 준비를 마친 뒤 출발할게요."
        if result['route'].get('partial'):
            reply+=' 요청한 영역 중 갈 수 있는 일부 구간만 포함돼 있어요. 표시된 구간을 확인해 주세요.'
        result['approval_message_id']=self.message(conversation,'assistant',reply)
        self.save_plan(conversation,result)

    async def run_route(self, conversation, result):
        final='completed'
        failure=None
        try:
            await self.calculate_route(conversation,result)
        except asyncio.CancelledError:
            final='canceled'
            failure='경로 계산을 취소했어요. 목적지는 유지했으며 주행은 시작하지 않았어요.'
            if self.runtime and self.runtime.task and not self.runtime.task.done():
                await self.runtime.cancel()
                if self.runtime.cancel_task: await asyncio.shield(self.runtime.cancel_task)
            if self.runtime and self.runtime.state.get('phase')=='cancel_failed':
                final='failed'
                failure='경로 계산이 중단됐지만 차량 준비 취소를 확인하지 못했어요. 차량 상태를 확인해 주세요.'
            self.message(conversation,'assistant',failure)
        except Exception as error:
            final='failed'
            record(self,'route_error',message=str(error))
            from .runtime import preparation_failure
            failure=preparation_failure(str(error)) if self.state.get('phase')=='preparing' else str(error)
            self.message(conversation,'assistant','목적지는 유지했지만 경로를 완성하지 못했어요. '+failure)
        finally:
            if final!='completed':
                result['approval']='destination_pending'
                result['route'].update(status=final,message=failure,legs=[])
                self.save_plan(conversation,result)
            self.update(final,failure or '경로 계산 완료 · 주행 허가를 기다립니다.')

    def release_unstarted_approval(self, conversation):
        result = self.preview(conversation)
        if result and not result.get('mission_id') and result.get('approval') == 'approved':
            self.settle_approval(conversation, result)

    async def reserve_planner_memory(self):
        # A static planner has no cameras/SLAM/controller. Retain a text model
        # only with bounded headroom; live execution always evicts explicitly.
        if getattr(self.ai,'resources',None) and not self.manager.bridge.state.get('ready'):
            from pathlib import Path
            try:
                available = next(int(line.split()[1])*1024 for line in Path('/proc/meminfo').read_text().splitlines() if line.startswith('MemAvailable:'))
                reserve = max(1536*1024**2, self.manager.catalog.width*self.manager.catalog.height*96+512*1024**2)
                if available >= reserve:
                    record(self,'planner_memory_reserved',available_bytes=available,reserve_bytes=reserve)
                    return
            except (OSError,ValueError,StopIteration):
                pass
        await self.release_model()

    async def release_model(self):
        if getattr(self.ai, 'provider', None) == 'ollama':
            if getattr(self.ai, 'resources', None):
                await self.ai.resources.release()
            else:
                from .local_ai import evict_models
                await evict_models()

    async def execute_result(self, conversation, result, key):
        token=context.set({**context.get(),'request_key':key,'conversation_id':conversation,
                           'plan_request_key':result['request_key']})
        try:
            return await self.execute_approved_result(conversation,result,key)
        finally:
            context.reset(token)

    async def execute_approved_result(self, conversation, result, key):
        if result.get('approval')!='approved':
            raise ValueError('먼저 지도에서 계획을 확인하고 주행을 허가해 주세요.')
        record(self,'plan_approved',request_key=result['request_key'],execution_request_key=key,
               stops=result['plan']['stops'])
        # Manager rechecks live telemetry, metric geometry and every Nav2 leg.
        decision = result['decision']
        mission = await self.manager.start({'request_key':key,
            'place_id':decision['place_id'], 'task':decision['task'],
            'question':decision.get('question') or result['request'], 'quantity_text':result['request'],
            'nearest':decision.get('nearest',False), 'category':decision.get('category','')},approved_plan=result['plan'])
        self.db.execute('DELETE FROM map_intents WHERE conversation=?',(conversation,));self.db.commit()
        result['mission_id'] = mission['id']
        self.save_plan(conversation, result)
        self.update('executing', '현재 위치에서 경로를 재검사하고 임무를 수행합니다.')
        self.message(conversation, 'assistant', '주행 요청을 접수했습니다. 임무 카드에서 경로 확인과 주행 진행 상태를 볼 수 있습니다.', mission['id'])
        await asyncio.shield(self.manager.runner)
        finished = next(m for m in self.manager.history() if m['id'] == mission['id'])
        if finished.get('result') and finished['state'] == 'succeeded':
            self.report_analysis(conversation, finished, finished['result'])
        else:
            self.message(conversation, 'assistant', finished['message'], mission['id'])
        return 'completed' if finished['state']=='succeeded' else finished['state']

    def validate_execution(self,conversation,request_key):
        if self.manager.active or self.manager.bridge.state.get('external_goal'):
            raise ValueError('진행 중인 임무를 먼저 완료하거나 취소해 주세요.')
        if self.manager.bridge.mode != 'live':
            raise ValueError('화면 미리보기 모드입니다. 실제 이동은 live 모드에서 실행하세요.')
        result = self.preview(conversation)
        if not result or result['request_key'] != request_key:
            raise ValueError('계획이 변경됐습니다. 최신 계획을 확인하세요.')
        if result.get('mission_id'):
            raise ValueError('이미 실행한 계획입니다. 다시 요청하세요.')
        if result.get('approval')!='pending':
            raise ValueError('수정한 계획을 먼저 확인한 뒤 주행을 허가해 주세요.')
        if result['plan']['map_fingerprint'] != self.manager.catalog.fingerprint:
            raise ValueError('지도가 변경되어 다시 요청해야 합니다.')
        from .plan_preview import planning_signature
        if result.get('signature') != planning_signature(self.manager.catalog) or not self.plan_display_current(result):
            raise ValueError('지도·대상 위치나 카메라 정보가 변경됐습니다. 다시 요청하세요.')
        if result['route']['status'] != 'planned':
            raise ValueError('경로가 완성되지 않은 계획입니다.')
        reviewed_count(result['decision']['task'], result['plan'], result['request'])
        return result

    def mark_revision(self,conversation,result,from_button=False):
        if result.get('approval')=='revision_requested' and result.get('revision_message_id'):return
        if from_button:
            self.message(conversation,'user','아니요, 수정할게요.')
        result['approval']='revision_requested';self.save_plan(conversation,result)
        result['revision_message_id']=self.message(conversation,'assistant','알겠어요, 이 계획으로는 출발하지 않을게요. 어느 장소나 구간이 달랐나요? 말로 알려주시거나 지도에서 살펴볼 대상을 직접 표시해 주세요!')
        self.save_plan(conversation,result)

    async def revise_plan(self,conversation,request_key,review_id=None):
        async with self.lock:
            if self.busy or self.manager.active:raise ValueError('진행 중인 요청이 끝나거나 취소된 뒤 수정해 주세요.')
            result=self.preview(conversation)
            self.validate_review(result, review_id)
            if not result or result.get('request_key')!=request_key or result.get('mission_id'):
                raise ValueError('최신 계획을 확인해 주세요.')
            self.mark_revision(conversation,result,from_button=True)
            return {'accepted':True}

    async def execute_plan(self, conversation, request_key, review_id=None):
        async with self.lock:
            if self.continuing_plan(conversation, request_key, 'execute'):
                return {'accepted':True, 'in_progress':True}
            from .offline_lock import ensure_no_discovery
            ensure_no_discovery()
            if self.busy:
                raise ValueError('현재 대화 요청이 끝난 뒤 실행하세요.')
            result=self.validate_execution(conversation,request_key)
            self.validate_review(result, review_id)
            self.message(conversation,'user','맞아요, 이 계획으로 주행을 허가할게요.')
            result['approval']='approved';self.save_plan(conversation,result)
            self.begin_operation(conversation, request_key, 'execute')
            self.update('preparing','주행 허가를 받았습니다. 현재 주행 준비 상태를 확인하고 있습니다.')
            # Explicit execution, never triggered by a readiness/status poll.
            self.task = asyncio.create_task(self.run_saved(conversation, result))
            await asyncio.sleep(0)
            return {'accepted':True}

    async def prepare_execution(self, conversation):
        # Approval owns the handoff, including an already running preparation.
        self.update('preparing','주행 허가를 받았습니다. 현재 주행 준비 상태를 확인하고 있습니다.')
        self.message(conversation, 'assistant', '주행 허가를 받았어요. 준비 상태를 확인하고, 필요한 준비가 끝나면 승인한 목적지로 출발할게요.')
        try:
            await self.release_model()
            if self.runtime:
                await self.finish_preparation_cancel()
                if self.runtime.task and not self.runtime.task.done():
                    await self.wait_preparation()
                    if self.runtime.state.get('phase') not in ('ready','localized'):
                        raise RuntimeError(self.runtime.state.get('message') or '진행 중인 주행 준비가 중단됐습니다.')
            try:
                self.manager.ensure_available()
                return
            except ValueError:
                if not self.runtime: raise
            await self.runtime.prepare()
            await self.wait_preparation()
            if self.runtime.state.get('phase') != 'ready':
                raise ValueError(self.runtime.state.get('message') or '주행 준비를 완료하지 못했습니다.')
            self.manager.ensure_available()
        except asyncio.CancelledError:
            if self.runtime:
                await self.runtime.cancel()
                if self.runtime.cancel_task:
                    await asyncio.shield(self.runtime.cancel_task)
            raise

    async def run_saved(self, conversation, result):
        failure=None
        try:
            await self.prepare_execution(conversation)
            await self.review_changed_start(conversation,result)
            final = await self.execute_result(conversation, result, result['request_key']+'-execute')
        except asyncio.CancelledError:
            await self.manager.cancel()
            if self.manager.runner: await asyncio.shield(self.manager.runner)
            row = self.db.execute('SELECT body FROM missions WHERE request_key=?',
                                  (result['request_key']+'-execute',)).fetchone()
            if row:
                mission = json.loads(row[0])
                final = 'completed' if mission['state']=='succeeded' else mission['state']
                failure = mission['message']
                if not result.get('mission_id'):
                    self.settle_approval(conversation, result)
                if mission['state'] == 'succeeded' and mission.get('result'):
                    self.report_analysis(conversation, mission, mission['result'])
                else:
                    self.message(conversation,'system',failure,mission['id'])
            elif self.runtime and self.runtime.state.get('phase')=='cancel_failed':
                final = 'failed'
                failure = '주행 준비 취소를 확인하지 못했습니다. 차량 상태를 확인해 주세요.'
                self.message(conversation,'system',failure)
            else:
                final = 'canceled'
                failure = '주행 요청을 취소했습니다. 임무를 시작하지 않았습니다.'
                self.message(conversation,'system',failure)
        except Exception as error:
            from .runtime import preparation_failure
            record(self,'execution_error',error_type=type(error).__name__,message=str(error))
            failure=preparation_failure(str(error))
            self.message(conversation, 'assistant', '승인한 주행을 시작하지 못했어요. '+failure)
            final = 'failed'
        if final in ('failed', 'canceled'):
            self.release_unstarted_approval(conversation)
        self.update(final, failure or '다음 요청을 입력할 수 있습니다.')

    async def review_changed_start(self,conversation,result):
        result.pop('location_unverified', None)
        from .location_readiness import location_ready
        state=self.manager.bridge.state
        start=state.get('pose');old=result.get('start')
        if not location_ready(state):raise ValueError('현재 위치를 확인한 뒤 주행을 허가해 주세요.')
        if result.get('start_source')=='live' and old and math.hypot(start['x']-old['x'],start['y']-old['y'])<=.5 and abs(math.atan2(math.sin(start['yaw']-old['yaw']),math.cos(start['yaw']-old['yaw'])))<=.15:
            return False
        from .plan_preview import changed_aisle_entry
        if changed_aisle_entry(result['plan'],old,start):
            self.invalidate_origin(conversation,result)
            raise ValueError('차량이 주차열 반대쪽으로 이동했어요. 촬영 방향과 경로를 다시 확인해 주세요.')
        # Localization may settle without any physical movement. Refresh the
        # route to the SAME approved stops; route updates do not revoke consent.
        result.update(start=copy.deepcopy(start),start_source='live',start_node_id=None)
        self.update('planning','현재 차량 위치에서 경로를 다시 표시하고 있어요. 아직 출발하지 않아요.')
        legs=[];current=start
        try:
            from .parking_policy import route_stops, validate_aisle_leg
            waypoints = route_stops(result['plan'])
            for i,stop in enumerate(waypoints):
                path=await self.manager.bridge.call('plan',pose=stop['pose'],start=current,timeout=35)
                if not path:raise ValueError('현재 위치에서 연결되는 경로를 찾지 못했어요.')
                validate_aisle_leg(result['plan'],i,path,waypoints)
                legs.append({'stop':i+1,'path':path,'length_m':sum(math.hypot(b['x']-a['x'],b['y']-a['y']) for a,b in zip(path,path[1:]))})
                current=stop['pose']
            result['route']={'status':'planned','legs':legs,'message':'현재 위치에서 경로를 갱신했어요.','static_only':False}
            from .path_motion import describe_route
            describe_route(result['route'])
            reply='최신 추정 위치로 경로를 갱신했어요. 허가한 목적지와 경유점은 그대로 유지해 출발할게요.'
        except (ValueError,RuntimeError,asyncio.TimeoutError) as error:
            result['route']={'status':'failed','legs':[],'message':str(error),'static_only':False}
            reply='현재 위치에서 경로를 완성하지 못했어요. 아직 출발하지 않았어요. '+str(error)
        result['approval_message_id']=self.message(conversation,'assistant',reply)
        self.save_plan(conversation,result)
        if result['route']['status'] != 'planned':
            raise ValueError(result['route']['message'])
        return False

    async def analyze_last(self, conversation, question, mission_id=None):
        import base64
        previous = next((mission for mission in self.missions(conversation) if mission.get('photos') and (not mission_id or mission['id']==mission_id)), None)
        if not previous:
            if mission_id:
                raise ValueError('이 대화에서 선택한 촬영 기록을 찾을 수 없어요.')
            self.message(conversation, 'assistant', '이 대화에서 촬영한 사진이 아직 없어요. 현장 사진을 찍은 뒤에 함께 살펴볼 수 있어요.')
            return
        saved = previous['photos']
        if mission_id and all(photo.get('track_frame') for photo in saved):
            # When a time-limited survey was inconclusive, use the other original
            # viewpoints first. An already observed vacancy keeps its source frame.
            reports = self.db.execute(
                'SELECT r.body FROM chat_analysis_reports r JOIN chat_messages m ON m.id=r.message_id '
                'WHERE m.conversation=? AND m.mission=? ORDER BY m.rowid DESC', (conversation, mission_id))
            examined = set()
            for (body,) in reports:
                report = json.loads(body)
                if report.get('basis') == 'visible_empty_bay':
                    names = {name for view in report['views'] for name in view['files']}
                    saved = [photo for photo in saved if photo['file'] in names] or saved
                    break
                examined.update(report.get('examined_files', ()))
            else:
                saved = [photo for photo in saved if photo['file'] not in examined] or saved
        photos = [{**p, 'jpeg':base64.b64encode((self.manager.root/p['file']).read_bytes()).decode()}
                  for p in saved]
        if mission_id:
            question = previous.get('question') or question
            detail = previous.get('observation_plan',{}).get('image_detail')
            if detail:
                for photo in photos:
                    photo['image_detail'] = detail
        if previous.get('observation_plan',{}).get('departure') and not previous.get('departure_confirmed_at'):
            from .parking_policy import confirm_departure
            confirm_departure(self.manager.catalog,previous['observation_plan'],await self.manager.bridge.call('status',timeout=10))
        self.update('analyzing', '이 대화에서 촬영한 기존 사진을 다시 분석합니다. 새 촬영은 하지 않습니다.')
        result = await self.ai.analyze(question, previous.get('place_name','이전 장소'), photos)
        self.message(conversation,'assistant','저장 사진을 기준으로 분석했습니다. 현재 현장을 새로 확인한 결과는 아닙니다.',previous['id'])
        self.report_analysis(conversation, previous, result)

    def report_analysis(self, conversation, mission, result):
        self.message(conversation, 'assistant', result['summary'], mission['id'], generated=True,
                     report=analysis_report(result, mission['photos']))

    async def cancel_operation(self, identity):
        async with self.lock:
            if not self.busy or any(self.state.get(key) != identity.get(key)
                                    for key in ('conversation_id','request_key','operation_id','plan_operation')):
                raise RuntimeError('표시된 요청이 종료되었거나 변경됐습니다. 현재 상태를 확인해 주세요.')
            return await self.cancel()

    async def cancel(self):
        if self.busy and self.state['phase'] != 'canceling':
            self.update('canceling', '요청 취소·메모리 해제 중입니다.')
            self.task.cancel()
        return {'message': '요청 취소를 접수했습니다.'}

    async def close(self):
        await self.cancel()
        if self.task:
            await self.task
