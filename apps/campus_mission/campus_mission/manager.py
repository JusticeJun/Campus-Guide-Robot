import asyncio
import base64
import copy
import json
import math
import re
from pathlib import Path
import sqlite3
import time
import uuid

from .catalog import Place, Pose, heading_candidates, path_score
from .photo_policy import reviewed_count
from .semantic import ObservationPlanner
from .evaluation import EvaluationRecorder, context, record

TERMINAL = {'succeeded','failed','canceled','interrupted','analysis_failed'}


class Manager:
    def __init__(self, catalog, bridge, ai, data_dir):
        self.catalog, self.bridge, self.ai = catalog, bridge, ai
        self.root = Path(data_dir)
        self.root.mkdir(parents=True, exist_ok=True)
        self.evaluation = EvaluationRecorder(self.root/'evaluation')
        self.ai.evaluation = self.evaluation
        record(self, 'service_started', map_id=catalog.map_id, map_fingerprint=catalog.fingerprint,
               provider=getattr(ai, 'provider', None), llm=getattr(ai, 'llm', None),
               vlm=getattr(ai, 'vlm', None))
        self.db = sqlite3.connect(self.root/'missions.sqlite3')
        self.db.execute('CREATE TABLE IF NOT EXISTS missions (id TEXT PRIMARY KEY, request_key TEXT UNIQUE, body TEXT)')
        self.active = None
        self.runner = None
        self.lock = asyncio.Lock()
        self.require_armed = False
        self.stop = asyncio.Event()
        self.pause_requested = False
        self.places = []
        self.resume_event = asyncio.Event()
        self.resume_event.set()
        self.pause_task = None
        # No automatic restart/movement after a process crash.
        for row in self.db.execute('SELECT id, body FROM missions').fetchall():
            mission = json.loads(row[1])
            if mission['state'] not in TERMINAL:
                mission.update(state='interrupted', message='임무 서버가 재시작되었습니다. 자동 재개하지 않습니다.')
                mission.setdefault('events',[]).append({'at':time.time(), 'state':'interrupted',
                                                        'message':mission['message']})
                self.persist(mission)

    def persist(self, mission):
        mission['updated_at'] = time.time()
        self.db.execute('INSERT INTO missions VALUES (?, ?, ?) ON CONFLICT(id) DO UPDATE SET body=excluded.body',
                        (mission['id'], mission['request_key'], json.dumps(mission,ensure_ascii=False)))
        self.db.commit()

    def history(self, limit=40):
        rows = self.db.execute('SELECT body FROM missions ORDER BY rowid DESC LIMIT ?', (limit,))
        return [json.loads(row[0]) for row in rows]

    def update(self, mission, state, message, **extra):
        mission.update(state=state, message=message, **extra)
        mission['events'].append({'at':time.time(),'state':state,'message':message})
        self.persist(mission)
        record(self, 'mission_state', request_key=mission['request_key'], mission_id=mission['id'],
               nav_goal_id=mission.get('nav_goal_id'), state=state, message=message,
               goal=mission.get('goal'), result=mission.get('result'))

    def ensure_available(self, resuming=False):
        if getattr(self, 'preparation_in_progress', lambda: False)():
            raise ValueError('주행 준비 또는 준비 취소 확인이 끝난 뒤 임무를 시작하세요.')
        if self.active and not resuming:
            raise ValueError('현재 임무를 완료하거나 취소한 뒤 새 임무를 시작하세요.')
        if self.bridge.mode != 'live':
            raise ValueError('화면 미리보기 모드입니다. 실제 이동은 live 모드에서 실행하세요.')
        state = self.bridge.state
        if self.require_armed:
            fcu = state.get('fcu') or {}
            if not fcu.get('connected') or not fcu.get('armed') or fcu.get('mode') != 'GUIDED':
                raise ValueError('먼저 주행 준비·시동 버튼으로 GUIDED·시동 상태를 확인하세요.')
        if not state.get('connected') or not state.get('ready') or not state.get('pose'):
            raise ValueError('주행 준비 상태가 아닙니다. 기존 navigation을 먼저 확인하세요.')
        if not state.get('map_match'):
            raise ValueError('실행 중인 ROS 지도와 장소 지도가 일치하지 않습니다.')
        if state.get('external_goal'):
            raise ValueError('다른 클라이언트의 Goal이 실행 중입니다. 먼저 취소하세요.')
        if not resuming and state.get('navigation') in ('accepting','executing','canceling'):
            raise ValueError('이전 Nav2 목표가 아직 종료되지 않았습니다. 취소 상태를 확인하세요.')

    def intent_places(self, prompt='', history=None):
        targets=self.catalog.semantic.targets()
        # Keep the on-device model context bounded. Retrieve named objects and
        # their children; do not send dozens of unrelated planting polygons.
        text=re.sub(r'\s+','',prompt+' '+' '.join(h['content'] for h in (history or [])[-6:]))
        matched={p.id for p in targets if any(re.sub(r'\s+','',a) in text for a in [p.name,*p.aliases] if a)}
        from .semantic_vocabulary import requested_kind
        category=requested_kind(prompt) or (requested_kind(text) if not matched else None)
        # Keep the facility catalogue ahead of incidentally retrieved children
        # of landmarks in the conversation, even on a densely annotated map.
        chosen=[p for p in targets if p.category==category]
        chosen.extend(p for p in targets if p.category!=category and p.id in matched)
        chosen.extend(p for p in targets if p.category!=category and p.id not in matched and p.parent_id in matched)
        if not prompt:
            chosen=targets
        return [*self.catalog.places.values(), *(chosen[:16] if prompt else chosen)]


    def observation_plan(self, request, start=None):
        target = request.get('place_id', '')
        from .entrance_area import automatic_area_plan
        area=automatic_area_plan(self,request,start)
        if area is not None:
            return area
        if request.get('task') in ('photograph','inspect') and target in self.catalog.places:
            from .semantic_vocabulary import compact
            from .semantic_relevance import mission_relevant
            place=self.catalog.places[target]
            from .semantic_vocabulary import destination_reference, entrance_area_requested, entrance_targets
            question=request.get('question','')
            places=[*self.catalog.places.values(),*self.catalog.semantic.targets()]
            question=destination_reference(question,places,target)
            original=destination_reference(request.get('source_text') or question,places,target)
            qualified=entrance_targets(original,places)
            if qualified is None:
                qualified=entrance_targets(question,places)
            if qualified is not None and len(qualified)==1 and qualified[0].id==target:
                # An explicitly labelled operator entrance waypoint is not the
                # same object as its namesake building or that building's other
                # door. Keep its saved viewing pose for a point observation.
                if entrance_area_requested(original):
                    from .observation_task import EntranceAreaRequired
                    raise EntranceAreaRequired(place,request['task'],original)
                if request.get('view_adjustment') or re.search(r'정면|더\s*가까이|멀리서|[0-9]\s*(?:m|미터)\s*떨어',original):
                    raise ValueError('저장된 입구의 촬영 구도를 바꾸려면 원하는 관찰 위치를 지도에 표시해 주세요.')
                return None
            names={compact(a) for a in [place.name,*place.aliases] if a}
            semantic=[f for f in self.catalog.semantic.features() if mission_relevant(f) and
                      names & {compact(a) for a in [f.name,*f.aliases] if a}]
            if len(semantic)>1:
                raise ValueError('같은 이름의 의미 대상이 여러 개입니다. 관찰할 시설을 구체적으로 지정해 주세요.')
            if semantic:target=semantic[0].id
        if not target.startswith('sem_'):
            return None
        task=request.get('task')
        if task not in ('navigate','photograph','inspect'):
            raise ValueError('지원하지 않는 의미 대상 임무입니다.')
        if task=='navigate':
            features=self.catalog.semantic.features()
            anchor=next((f for f in features if f.id==target),None)
            # A named building/cafe can be approached at its uniquely verified
            # entrance without treating the display-derived outline as metric.
            if anchor and anchor.kind in ('building','cafe'):
                entrances=[f for f in features if f.parent_id==anchor.id and f.kind=='entrance' and f.status=='verified']
                if len(entrances)==1:target=entrances[0].id
                elif len(entrances)>1:
                    from .observation_task import AmbiguousTarget
                    raise AmbiguousTarget(entrances)
        from .location_readiness import position_known
        if start is None and position_known(self.bridge.state):
            start=self.bridge.state['pose']
        plan=ObservationPlanner(self.catalog).plan(target, start,request.get('question',''),view_adjustment=request.get('view_adjustment',''),
            offer_views=task=='inspect' and not request.get('photo_quantity') and hasattr(self.ai,'choose_inspection_views'))
        if task=='navigate':
            if plan['observation_task']['relation'] not in ('target','parking_sections'):
                raise ValueError('이동만 요청할 때는 하나의 시설이나 입구를 지정해 주세요.')
            plan['stops']=plan['stops'][:1]
            plan['sample_coverage']=len(plan['stops'][0]['sample_ids'])/len(plan['samples'])
            plan['observation_task'].update(objective='approach_only',minimum_views=1)
            plan['source']='semantic_approach'
        return plan

    async def start(self, request, approved_plan=None):
        async with self.lock:
            if getattr(self,'require_approval',False) and approved_plan is None:
                raise ValueError('지도에 표시한 계획에 대한 주행 허가가 먼저 필요합니다.')
            key = request['request_key']
            row = self.db.execute('SELECT body FROM missions WHERE request_key=?', (key,)).fetchone()
            signature = {k:request.get(k) for k in ('place_id','task','question','category','nearest')}
            if row:
                previous = json.loads(row[0])
                if previous['request'] != signature:
                    raise ValueError('같은 요청 ID에 다른 임무를 사용할 수 없습니다.')
                return previous
            self.ensure_available()
            task = request['task']
            if task not in ('navigate','photograph','inspect'):
                raise ValueError('지원하지 않는 임무입니다.')
            if task == 'inspect' and not self.ai.enabled:
                raise ValueError('현장 분석용 모델이 준비되지 않았습니다. 사진 촬영은 별도로 가능합니다.')
            # Only Conversation's explicit approval path supplies this server-
            # stored snapshot. Replan routes, never silently move approved goals.
            observation_plan = copy.deepcopy(approved_plan) if approved_plan else await asyncio.to_thread(self.observation_plan, request)
            if approved_plan and (approved_plan['map_fingerprint']!=self.catalog.fingerprint or not approved_plan.get('stops')):
                raise ValueError('허가한 계획의 지도와 목적지를 다시 확인해 주세요.')
            if observation_plan and task in ('inspect','photograph'):
                from .parking_policy import add_departure,validate_departure
                if not approved_plan:
                    from .photo_policy import requested_quantity
                    quantity = requested_quantity(task, request.get('quantity_text', request.get('question', '')))
                    observation_plan = await asyncio.to_thread(add_departure, self.catalog, observation_plan,
                        self.bridge.state.get('pose'), request.get('question',''), survey=task=='inspect' and quantity is None)
                    from .view_selection import select_views
                    await select_views(self.ai, self.catalog, observation_plan, request.get('question',''),
                                       live_origin=self.bridge.mode=='live' and bool(self.bridge.state.get('pose')))
                validate_departure(self.catalog,observation_plan,request.get('question',''))
            capture_count = reviewed_count(task, observation_plan, request.get('quantity_text', request.get('question', '')))
            if observation_plan:
                candidates = [Place(id=observation_plan['target_id'],name=observation_plan['target_name'],
                                    observation_pose=Pose(**observation_plan['stops'][0]['pose']),approximate=False)]
            elif request.get('nearest'):
                candidates = [p for p in self.catalog.places.values() if p.category == request.get('category') and task in p.tasks]
            else:
                p = self.catalog.places.get(request.get('place_id'))
                candidates = [p] if p and task in p.tasks else []
            if not candidates:
                raise ValueError('현재 지도에 해당 임무를 지원하는 장소가 없습니다.')
            # Immutable copy: later edits cannot move an in-flight goal.
            mission = {'id':uuid.uuid4().hex,'request_key':key,'request':signature,
                       'task':task,'state':'planning','message':'도착 자세와 경로를 확인하고 있습니다.',
                       'map_id':self.catalog.map_id,'map_fingerprint':self.catalog.fingerprint,
                       'created_at':time.time(),'events':[],'photos':[], 'question':request.get('question',''),
                       'photo_count':capture_count,
                       'heading_policy':'flexible' if task=='navigate' else 'observation'}
            if approved_plan:mission['heading_policy']='approved_pose'
            if observation_plan:
                mission['observation_plan'] = observation_plan
            self.active = mission
            self.stop.clear()
            self.pause_requested = False
            self.resume_event.set()
            self.places = [p.model_copy(deep=True) for p in candidates]
            self.persist(mission)
            self.runner = asyncio.create_task(self.run(mission, self.places))
            await asyncio.sleep(0)
            return copy.deepcopy(mission)

    async def choose(self, mission, places):
        start = self.bridge.state['pose']
        # Limit expensive queries to the nearest three registered candidates.
        places.sort(key=lambda p: math.hypot(p.observation_pose.x-start['x'],p.observation_pose.y-start['y']))
        best = None
        deadline = time.monotonic() + 20.0
        for place in places[:3]:
            if time.monotonic() >= deadline:
                break
            # No route can beat its straight-line distance lower bound.
            if best is not None and math.hypot(
                    place.observation_pose.x-start['x'], place.observation_pose.y-start['y']) >= best[0]:
                continue
            goal = place.observation_pose
            headings = heading_candidates(start,goal) if mission['task']=='navigate' and mission.get('heading_policy')!='approved_pose' else [goal.yaw]
            for index, angle in enumerate(headings):
                await self.resume_event.wait()
                if self.stop.is_set():
                    raise asyncio.CancelledError()
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    break
                self.update(mission, 'planning', f'{place.name} 경로 계산 중 · 도착 방향 {index+1}/{len(headings)} 비교')
                pose = {'x':goal.x,'y':goal.y,'yaw':angle}
                planning_started = time.monotonic()
                try:
                    # Allow the planner's failure-only stages (15 s total),
                    # without delaying successful primary results or extending
                    # the mission's overall 20 s candidate-search deadline.
                    path = await self.bridge.call('plan', pose=pose, timeout=min(19.0, remaining),
                                                  planning_timeout=min(17.0, remaining))
                except (RuntimeError, asyncio.TimeoutError) as exc:
                    record(self, 'plan_attempt', goal=pose, place_id=place.id,
                           elapsed_s=time.monotonic()-planning_started,
                           error_type=type(exc).__name__, error=str(exc))
                    continue
                record(self, 'plan_attempt', goal=pose, place_id=place.id,
                       elapsed_s=time.monotonic()-planning_started,
                       pose_count=len(path) if path else 0, score=path_score(path) if path else None,
                       path=path[::max(1, (len(path)+79)//80)] if path else [])
                if not path:
                    continue
                candidate = (path_score(path), place, pose)
                if best is None or candidate[0] < best[0]:
                    best = candidate
                # A low-cost route near the straight-line lower bound does
                # not need four more full Ackermann heading searches.
                lower_bound = math.hypot(goal.x-start['x'], goal.y-start['y'])
                if candidate[0] <= max(1.0, lower_bound * 1.25):
                    break
        if best is None:
            raise RuntimeError('계산 시간 안에 통행 가능한 경로를 찾지 못했습니다. 지도와 주변 통로를 확인한 뒤 다시 요청해 주세요.')
        return best[1:]

    async def run(self, mission, places):
        sent = False
        token = context.set({**context.get(), 'request_key': mission['request_key'],
                             'mission_id': mission['id']})
        started = time.monotonic()
        record(self, 'mission_started', request=mission['request'], map_id=mission['map_id'],
               map_fingerprint=mission['map_fingerprint'],
               places=[p.model_dump() for p in places], human_correctness='not_reviewed')
        try:
            photos = []
            observation_plan=mission.get('observation_plan', {})
            stops = observation_plan.get('stops', [None])
            moving=observation_plan.get('capture_mode')=='on_route'
            checkpoints=stops[:-1] if moving else []
            survey = observation_plan.get('capture_track')
            if survey:
                checkpoints = survey['frames']
            captured=set()
            if moving:
                current=self.bridge.state['pose']
                from .parking_policy import route_stops, validate_aisle_leg
                waypoints = route_stops(observation_plan)
                next_progress = 0.0
                for index, checkpoint in enumerate(waypoints):
                    await self.resume_event.wait()
                    if self.stop.is_set():
                        raise asyncio.CancelledError()
                    now = time.monotonic()
                    if now >= next_progress or index + 1 == len(waypoints):
                        self.update(mission, 'planning', f'주행 전 경로를 확인하고 있어요. {index+1}/{len(waypoints)}구간')
                        next_progress = now + 1.0
                    try:
                        path=await self.bridge.call('plan',pose=checkpoint['pose'],start=current,timeout=35)
                    except RuntimeError as error:
                        raise RuntimeError(f'관찰 경로 {index+1}/{len(waypoints)}구간을 계산하지 못했어요. {error}') from error
                    if not path:raise RuntimeError('제안한 관찰 경로의 다음 지점까지 통행 가능한 길을 확인하지 못했어요.')
                    validate_aisle_leg(observation_plan, index, path, waypoints)
                    current=checkpoint['pose']
                stops=[stops[-1]]
            for stop_index, stop in enumerate(stops):
                mission.pop('nav_goal_id', None)
                if stop is not None:
                    places = [Place(id=mission['observation_plan']['target_id'],
                                    name=mission['observation_plan']['target_name'],
                                    observation_pose=Pose(**stop['pose']),approximate=False)]
                mission['stop_index'] = stop_index
                if moving:
                    # The final pose is already validated from its predecessor.
                    # NavigateThroughPoses follows this chain, including the exit.
                    place, pose = places[0], stop['pose']
                else:
                    place, pose = await self.choose(mission, places)
                await self.resume_event.wait()
                if self.stop.is_set():
                    raise asyncio.CancelledError()
                mission.update(place_id=place.id,place_name=place.name,goal=pose)
                # Each stop retains one Nav2 action through pause/resume.
                mission['nav_goal_id'] = uuid.uuid4().hex
                record(self, 'goal_selected', nav_goal_id=mission['nav_goal_id'], goal=pose,
                       place_id=place.id, heading_policy=mission['heading_policy'])
                departure_deadline = time.monotonic()+120
                while True:
                    await self.resume_event.wait()
                    if self.stop.is_set():
                        raise asyncio.CancelledError()
                    state = await self.bridge.call('status', timeout=10)
                    ext = state.get('external_navigation') or {}
                    if ext.get('fresh') and ext.get('fault_latched'):
                        raise RuntimeError('위치·속도 전송 오류가 남아 있습니다. 오류 복구·다시 준비 후 목적지를 선택하세요.')
                    if not state.get('map_match') or state.get('external_goal'):
                        raise RuntimeError('지도 일치 또는 다른 Goal 실행 상태를 확인하세요.')
                    if self.require_armed:
                        f = state.get('fcu') or {}
                        if not f.get('connected') or not f.get('armed') or f.get('mode') != 'GUIDED':
                            raise RuntimeError('GUIDED·시동 상태가 해제됐습니다. 다시 주행 준비를 진행하세요.')
                    if state.get('ready') and state.get('pose'):
                        sent = True  # Unknown RPC outcome still requires cancellation.
                        result = await self.bridge.call('navigate', goal_id=mission['nav_goal_id'], pose=pose,
                                                       observation=mission['task']!='navigate' and not (stop and stop.get('role')=='exit'), timeout=25,
                                                       **({'poses':[s['pose'] for s in waypoints],
                                                           'approach_guides':sum(s.get('role') == 'approach_via' for s in waypoints),
                                                           'precise_transit':bool(observation_plan.get('precise_transit'))}
                                                          if moving else {}))
                        if not (isinstance(result, dict) and result.get('accepted') is False and result.get('retryable')):
                            break
                        sent = False  # Worker explicitly confirmed no goal submission.
                    if time.monotonic() >= departure_deadline:
                        raise RuntimeError('출발 전 주행 준비가 복구되지 않았습니다: '+state.get('reason','상태 수신 대기'))
                    message = '경로 확인 완료 · 출발 준비 복구를 기다립니다: '+state.get('reason','상태 수신 대기')
                    if mission['message'] != message:
                        self.update(mission, 'planning', message)
                    await asyncio.sleep(.3)
                self.update(mission,'navigating',place.name+'으로 이동 중입니다.')
                last_sample = -float('inf')
                last_path = None
                while True:
                    await self.resume_event.wait()
                    if self.stop.is_set():
                        raise asyncio.CancelledError()
                    state = await self.bridge.call('status', timeout=10)
                    await self.resume_event.wait()
                    if state.get('goal_id') != mission['nav_goal_id']:
                        raise RuntimeError('현재 Nav2 Goal이 임무와 다릅니다.')
                    nav = state['navigation']
                    if time.monotonic()-last_sample >= 1 or nav in TERMINAL or nav == 'rejected':
                        last_sample = time.monotonic()
                        record(self, 'navigation_sample', nav_goal_id=mission['nav_goal_id'],
                               state={k:state.get(k) for k in ('pose','navigation','reason','ready',
                                   'pose_valid','pose_reason','localization_session_id',
                                   'distance_remaining','path_age','path_reason','nav_feedback',
                                   'tracking_path_age','tracking_path_goal_id',
                                   'fcu','external_navigation')})
                        current_path = state.get('path') or []
                        if current_path != last_path:
                            record(self, 'navigation_path', nav_goal_id=mission['nav_goal_id'],
                                   path=current_path, path_age=state.get('path_age'),
                                   note='Published path update; not necessarily a new planner search.')
                            last_path = copy.deepcopy(current_path)
                    if self.require_armed and nav in ('accepting', 'executing'):
                        fcu = state.get('fcu') or {}
                        if not fcu.get('connected'):
                            raise RuntimeError('차량 제어기 연결이 끊겨 주행을 중단했습니다.')
                        if not fcu.get('armed') or fcu.get('mode') != 'GUIDED':
                            mode = fcu.get('mode') or '미확인'
                            raise RuntimeError(f'차량이 자율 주행을 중단했습니다. 현재 모드는 {mode}입니다.')
                    if moving and nav=='executing':
                        from .moving_observation import capture_checkpoint
                        await capture_checkpoint(self,mission,checkpoints,captured,photos,state)
                    if nav == 'succeeded':
                        break
                    if nav in ('failed','rejected','canceled'):
                        reason = state.get('reason', '')
                        ext = state.get('external_navigation') or {}
                        if ext.get('fresh') and ext.get('fault_latched'):
                            detail = ('위치가 갑자기 달라져 주행을 멈췄습니다.' if ext.get('coordinate_fault') or 'discontinuity' in ext.get('reason', '')
                                      else '현재 위치를 확인할 수 없어 주행을 멈췄습니다.')
                            raise RuntimeError(detail+' 다시 준비한 뒤 목적지를 선택해 주세요.')
                        if any(term in reason for term in ('tracking loss', 'odometry_lost', 'stale_odom')):
                            raise RuntimeError('위치 추적이 끊겨 주행을 멈췄습니다. 다시 준비한 뒤 목적지를 선택해 주세요.')
                        if 'map correction' in reason:
                            raise RuntimeError('지도에서 현재 위치를 다시 확인해야 합니다. 다시 준비해 주세요.')
                        raise RuntimeError('주행이 중단됐습니다. 주변과 현재 위치를 확인한 뒤 다시 시도해 주세요.')
                    await asyncio.sleep(.1 if moving else .5)
                sent = False
                if mission['task'] == 'navigate':
                    self.update(mission,'succeeded','목적지에 도착했습니다. 다음 요청을 기다립니다.')
                    return
                exit_stop = stop and stop.get('role') == 'exit'
                if exit_stop or (moving and not observation_plan.get('departure')):
                    actual = state.get('pose')
                    if not actual or (math.hypot(actual['x']-pose['x'], actual['y']-pose['y']) > .25
                            or abs(math.remainder(actual['yaw']-pose['yaw'], math.tau)) > .12):
                        raise RuntimeError('관찰 경로의 종료 지점과 현재 위치·방향이 일치하지 않습니다.')
                    if exit_stop:
                        from .parking_policy import confirm_departure
                        confirm_departure(self.catalog, observation_plan, state)
                    continue
                # Nav2 confirmed this observation goal. Capture obtains a fresh
                # stationary image and records the actual pose at its timestamp.
                self.update(mission,'capturing','정지 후 새 카메라 사진을 확보하고 있습니다.')
                after = time.monotonic()
                for index in range(mission.get('photo_count', 2)):
                    deadline = time.monotonic()+15
                    while True:
                        if self.stop.is_set():
                            raise asyncio.CancelledError()
                        try:
                            photo = await self.bridge.call('capture', after=after, timeout=8)
                            break
                        except RuntimeError:
                            if time.monotonic() > deadline:
                                raise
                            await asyncio.sleep(.3)
                    name = f'{mission["id"]}_{len(mission["photos"])}.jpg'
                    (self.root/name).write_bytes(base64.b64decode(photo['jpeg'], validate=True))
                    photo.update(file=name, stop_index=stop_index)
                    saved_photo = {'file':name, 'stamp':photo['stamp'], 'pose':photo['pose'],
                                   'stop_index':stop_index, 'sample_ids':stop['sample_ids'] if stop else []}
                    if stop:
                        from .visual_observation import measure_cafe_frontage
                        frontage = await asyncio.to_thread(measure_cafe_frontage, self.catalog, observation_plan, saved_photo)
                        if frontage is not None:
                            saved_photo['cafe_frontage'] = photo['cafe_frontage'] = frontage
                    mission['photos'].append(saved_photo)
                    record(self, 'photo_captured', photos=[{'file':name,'stamp':photo['stamp'],
                           'pose':photo['pose'],'review_image':self.evaluation.photo(photo['jpeg'])}])
                    photos.append(photo)
                    self.persist(mission)
                    await asyncio.sleep(.6)
                    after = time.monotonic()
            if mission.get('observation_plan',{}).get('departure'):
                from .parking_policy import confirm_departure
                confirm_departure(self.catalog,mission['observation_plan'],await self.bridge.call('status',timeout=10))
                mission['departure_confirmed_at'] = time.time()
                self.persist(mission)
            if moving and (not captured or (not survey and len(captured)!=len(checkpoints))):
                if not observation_plan.get('departure'):
                    raise RuntimeError('관찰 구간을 통과했지만 판독에 쓸 사진을 확보하지 못했어요.')
                raise RuntimeError('주차장 밖으로 나왔지만 일부 지점의 사진을 제대로 확보하지 못했어요. 빈자리 판단은 하지 않았어요.')
            if self.stop.is_set():raise asyncio.CancelledError()
            if mission['task'] == 'photograph':
                self.update(mission,'succeeded','이동 중 요청한 구간을 촬영했어요.' if moving and not observation_plan.get('departure') else '이동 중 사진을 촬영하고 주차장 밖에 도착했어요.' if moving else '도착 후 사진을 촬영했습니다.')
                return
            self.update(mission,'analyzing','촬영한 사진의 현장 상태를 분석하고 있습니다.')
            try:
                question=mission['question'] or '현재 보이는 상태를 설명해 줘.'
                partial=mission.get('observation_plan',{}).get('observation_task',{}).get('coverage_scope')=='verified_sections_only'
                if mission.get('observation_plan',{}).get('sample_coverage',1)<1:question+=' 선택 영역 중 일부만 관찰했습니다. 사진에 보이지 않는 구간까지 이상이 없거나 빈자리가 있다고 판단하지 마세요.'
                if partial:question+=' 관찰 범위는 위치가 검증된 일부 주차열뿐입니다. 보이는 주차면만 설명하고 전체 주차장의 여유나 총 빈자리 수를 추정하지 마세요.'
                surface_only=mission.get('observation_plan',{}).get('observation_task',{}).get('coverage_scope')=='observed_surface_only'
                if surface_only:question+=' 위치가 확인된 시설 전면 일부를 관찰한 사진입니다. 가려진 내부나 반대편의 상태, 전체 인원·좌석 수는 추정하지 마세요.'
                point_only=mission.get('observation_plan',{}).get('observation_task',{}).get('coverage_scope')=='user_destination_view_only'
                if point_only:question+=' 한 도착점에서 촬영한 사진입니다. 사진에 실제로 보이는 상황만 설명하고, 시야 밖의 상태나 장소 전체의 인원수를 추정하지 마세요.'
                area_views=mission.get('observation_plan',{}).get('observation_task',{}).get('coverage_scope')=='mapped_visible_area_only'
                if area_views:question+=' 제안된 여러 관찰점에서 찍은 화면에 실제로 보이는 상황만 설명하세요. 겹치는 시야의 사람을 합산하거나 시야 밖을 포함한 전체 인원이나 전체 상태를 추정하지 마세요.'
                # This resolution choice belongs to the current question. A
                # later request to read text from the original can use full detail.
                if observation_plan.get('image_detail'):
                    for photo in photos:
                        photo['image_detail'] = observation_plan['image_detail']
                result = await self.ai.analyze(question,place.name,photos)
                if area_views:
                    result['coverage_scope']='mapped_visible_area_only'
                    result.setdefault('limitations',[]).append('지도에서 제안한 관찰점에서 촬영한 범위만 확인했어요. 서로 겹치거나 보이지 않는 구역이 있을 수 있어요.')
                if point_only:
                    result['coverage_scope']='user_destination_view_only'
                    result.setdefault('limitations',[]).append('도착점에서 촬영한 화면에 보이는 범위만 확인했어요.')
                if surface_only:
                    result['coverage_scope']='observed_surface_only'
                    result.setdefault('limitations',[]).append('확인된 전면에서 보이는 부분만 관찰했으며 가려진 내부·반대편은 확인하지 않았어요.')
                if survey:
                    result['capture_coverage'] = {'planned': len(checkpoints), 'captured': len(captured),
                                                  'missing': sorted(set(range(len(checkpoints))) - captured)}
                    result.setdefault('limitations', []).append(
                        f"직선 구간에서 {len(captured)}장의 사진을 확보했고, {result.get('examined_views',len(captured))}장을 판독했어요. 판독하지 않은 구간이나 가려진 자리는 알 수 없어요.")
                if partial:
                    result['coverage_scope']='verified_sections_only'
                    if not survey:
                        result['summary']='확인한 일부 주차열의 결과예요. '+result['summary']
                    result.setdefault('limitations',[]).append('주차장 전체의 빈자리 여부·총 개수는 확인하지 않았습니다.')
            except Exception as exc:
                self.update(mission,'analysis_failed',str(exc))
                return
            if self.stop.is_set():
                raise asyncio.CancelledError()
            self.update(mission,'succeeded','관찰 결과를 확인하세요.', result=result)
        except asyncio.CancelledError:
            self.update(mission,'pausing' if self.pause_requested else 'canceling','이동 정지 요청을 확인하고 있습니다.')
            try:
                await self.bridge.call('stop_motion', goal_id=mission.get('nav_goal_id'), timeout=6)
            except Exception:
                # Still cancel Nav2 if the dedicated zero-output service is unavailable.
                if sent:
                    mission['cancel_unconfirmed'] = True
            if sent:
                await self.cancel_navigation(mission)
            if mission.get('cancel_unconfirmed'):
                self.update(mission,'interrupted','정지 요청을 보냈지만 종료 또는 차량 정지를 확인하지 못했습니다. 차량 상태를 확인하세요.')
            else:
                self.update(mission,'canceled','임무가 취소되었습니다.')
        except Exception as exc:
            if sent:
                await self.cancel_navigation(mission)
            self.update(mission,'failed',str(exc))
        finally:
            if self.pause_task and not self.pause_task.done():
                self.pause_task.cancel()
            self.active = None
            record(self, 'mission_finished', nav_goal_id=mission.get('nav_goal_id'),
                   state=mission['state'], message=mission['message'], elapsed_s=time.monotonic()-started,
                   goal=mission.get('goal'), result=mission.get('result'), photos=mission['photos'],
                   human_correctness='not_reviewed')
            context.reset(token)

    async def cancel_navigation(self, mission):
        try:
            target = mission.get('nav_goal_id', mission['id'])
            await self.bridge.call('cancel', goal_id=target, timeout=12)
            for _ in range(20):
                s = await self.bridge.call('status', timeout=5)
                if s.get('goal_id') != target or s.get('navigation') not in ('accepting','executing','canceling'):
                    return
                await asyncio.sleep(.25)
            mission['cancel_unconfirmed'] = True
            self.persist(mission)
        except Exception:
            mission['cancel_unconfirmed'] = True
            self.persist(mission)

    def require_current_mission(self, mission_id):
        if mission_id is not None and (not self.active or self.active['id'] != mission_id):
            raise RuntimeError('표시된 임무가 종료되었거나 변경됐습니다. 현재 상태를 확인해 주세요.')

    async def pause(self, mission_id=None):
        async with self.lock:
            self.require_current_mission(mission_id)
            if not self.active or self.active['state'] not in ('planning','navigating','pausing','paused'):
                raise ValueError('경로 준비 또는 이동 중인 임무만 일시정지할 수 있습니다.')
            if not self.pause_requested:
                self.pause_requested = True
                self.resume_event.clear()
                self.update(self.active,'pausing','현재 Goal을 유지하며 주행 출력을 정지합니다.')
                self.pause_task = asyncio.create_task(self.confirm_pause(self.active))
            return {'message':'일시정지를 요청했습니다. 정지 완료 상태를 확인하세요.'}

    async def confirm_pause(self, mission):
        try:
            await self.bridge.call('stop_motion', goal_id=mission.get('nav_goal_id'), timeout=6)
            for _ in range(30):
                state = await self.bridge.call('status', timeout=3)
                if state.get('stationary'):
                    if self.active is mission and self.pause_requested:
                        self.update(mission,'paused','일시정지했습니다. 현재 Goal·시동·위치추정을 유지합니다.')
                    return
                await asyncio.sleep(.25)
            raise RuntimeError('차량 정지를 확인하지 못했습니다.')
        except asyncio.CancelledError:
            return
        except Exception as exc:
            if self.active is mission and self.pause_requested:
                mission['cancel_unconfirmed'] = True
                self.update(mission,'canceling',str(exc)+' 임무 취소를 요청합니다.')
                self.pause_requested = False
                self.stop.set()
                self.runner.cancel()

    async def resume(self, mission_id=None):
        async with self.lock:
            self.require_current_mission(mission_id)
            if not self.active or self.active['state'] != 'paused':
                raise ValueError('정지가 확인된 일시정지 임무만 재개할 수 있습니다.')
            self.ensure_available(resuming=True)
            mission = self.active
            if mission.get('nav_goal_id'):
                state = await self.bridge.call('status', timeout=5)
                if state.get('goal_id') != mission['nav_goal_id'] or state.get('navigation') not in ('accepting','executing','succeeded'):
                    raise ValueError('기존 Nav2 Goal이 종료되었습니다. 임무 취소 후 새 목적지를 주세요.')
            await self.bridge.call('resume_motion', goal_id=mission.get('nav_goal_id'), timeout=6)
            self.pause_requested = False
            self.update(mission,'navigating' if mission.get('nav_goal_id') else 'planning','기존 임무를 재개합니다.')
            self.resume_event.set()
            return {'message':'기존 Goal로 임무를 재개합니다.'}

    async def cancel(self, mission_id=None):
        async with self.lock:
            self.require_current_mission(mission_id)
            return await self._cancel()

    async def _cancel(self):
        self.pause_requested = False
        if self.active:
            if self.pause_task and not self.pause_task.done():
                self.pause_task.cancel()
            if not self.stop.is_set():
                self.stop.set()
                if self.runner:
                    if not self.runner.done():
                        self.runner.cancel()
            return {'message':'취소 요청을 전달했습니다. 완료 상태를 확인하세요.'}
        return {'message':'실행 중인 웹 임무가 없습니다.'}

    async def close(self):
        await self.cancel()
        if self.runner:
            try:
                await asyncio.wait_for(asyncio.shield(self.runner), 20)
            except (Exception, asyncio.CancelledError):
                pass
        await self.bridge.close()
        self.db.close()
        await asyncio.to_thread(self.evaluation.close)
