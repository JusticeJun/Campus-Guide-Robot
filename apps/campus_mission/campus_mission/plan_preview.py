"""Read-only mission planning: no Runtime.prepare, arming or navigation goals."""
import asyncio,json,math,os,signal,tempfile,copy,hashlib
import uuid
from collections import OrderedDict
from pathlib import Path
from .catalog import Pose
from .semantic import ObservationPlanner
from .path_motion import MAX_APPROACH_REVERSE_M, describe_route, motion_segments
from .photo_policy import requested_quantity, captures_per_stop


_routes = OrderedDict()

async def static_route(catalog,start,stops,before_spawn=None):
    # Cache only static geometry. Actual execution always recomputes live paths.
    source = Path(__file__).resolve().parents[3]/'rover_navigation'
    files = [source/'config/nav2_rtab.yaml', *sorted((source/'rover_navigation').glob('*.py'))]
    config_hash = hashlib.sha256(b''.join(p.read_bytes() for p in files)).hexdigest()
    key = json.dumps([catalog.fingerprint, config_hash, start, stops], sort_keys=True)
    if key in _routes:
        _routes.move_to_end(key)
        return {**copy.deepcopy(_routes[key]), 'cached':True}
    if before_spawn:await before_spawn()
    result = await _static_route(catalog,start,stops)
    if result['status']=='planned':
        _routes[key]=copy.deepcopy(result)
        while len(_routes)>8: _routes.popitem(last=False)
    return result


async def _static_route(catalog,start,stops,snapshot=None):
    env=os.environ.copy()
    # A previous worker can still be terminating. Only this request's
    # publisher and planner may discover each other's map and services.
    tag = uuid.uuid4().hex
    env.update(ROS_DOMAIN_ID='97',RMW_IMPLEMENTATION='rmw_cyclonedds_cpp',ROS_LOCALHOST_ONLY='0',
        CYCLONEDDS_URI=('<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="lo"/></Interfaces>'
            '<AllowMulticast>false</AllowMulticast></General><Discovery>'
            f'<Tag>{tag}</Tag><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>50</MaxAutoParticipantIndex>'
            '<Peers><Peer Address="localhost"/></Peers></Discovery></Domain></CycloneDDS>'))
    app_root=str(Path(__file__).resolve().parents[1]);env['PYTHONPATH']=app_root+os.pathsep+env.get('PYTHONPATH','')
    with tempfile.TemporaryDirectory(prefix='campus-plan-preview-') as work:
        folder=Path(work);request=folder/'request.json'
        geometry = None
        if snapshot is not None:
            geometry = {k:v for k,v in snapshot.items() if k != 'data'}
            (folder/'live.costmap').write_bytes(snapshot['data'])
        request.write_text(json.dumps({'map_yaml':str(catalog.map_yaml),'places_file':str(catalog.path),
            'map_fingerprint':catalog.fingerprint,'start':start,'stops':stops,'snapshot':geometry}))
        log=(folder/'worker.log').open('w')
        # Fixed shell program; only a generated temporary filename is passed as argv.
        command='source /opt/ros/humble/setup.bash; source "$HOME/ros2_ws/install/setup.bash"; exec /usr/bin/python3 -m campus_mission.route_preview_worker "$1"'
        proc=await asyncio.create_subprocess_exec('/bin/bash','-c',command,'preview-worker',str(request),
                    env=env,stdout=log,stderr=log,start_new_session=True)
        try:
            await proc.wait()
            result=folder/'result.json'
            if not result.exists():raise RuntimeError('분리된 경로 계산기를 실행하지 못했습니다. ROS planner 설치를 확인하세요.')
            outcome = json.loads(result.read_text())
            outcome['static_only'] = snapshot is None
            return outcome
        finally:
            # Kill the entire isolated group, including a planner left by an interrupted worker.
            try:os.killpg(proc.pid,signal.SIGTERM)
            except ProcessLookupError:pass
            try:await asyncio.wait_for(proc.wait(),8)
            except asyncio.TimeoutError:
                pass
            # The worker may already have exited on TERM while its native
            # planner is still searching. Reap the entire private group.
            try:os.killpg(proc.pid,signal.SIGKILL)
            except ProcessLookupError:pass
            await proc.wait()
            log.close()


def planning_signature(catalog):
    # Include pose policy so an older reviewed plan cannot authorize new goals.
    with catalog.semantic.connect() as db:
        versions=db.execute('SELECT id,revision FROM features ORDER BY id').fetchall()
        camera=db.execute("SELECT value FROM metadata WHERE key='camera_model'").fetchone()
    return hashlib.sha256(json.dumps(['reviewed-poses-v17-in-aisle-approach',catalog.fingerprint,versions,camera,
        [p.model_dump() for p in catalog.places.values()]],sort_keys=True).encode()).hexdigest()


def planning_start(manager, specified=None):
    if specified is not None:
        raise ValueError('출발점은 로버의 현재 위치만 사용할 수 있어요.')
    state=manager.bridge.state
    from .location_readiness import location_ready
    if location_ready(state):
        return Pose.model_validate(state['pose']).model_dump(), 'live', None
    # A test setting left in mission.env must never replace a real rover's
    # location or authorize a plan from an invented origin.
    test_origin=(os.environ.get('CAMPUS_PLAN_TEST_ORIGIN','').strip()
                 if manager.bridge.mode != 'live' else '')
    if test_origin:
        values=[float(v) for v in test_origin.split(',')]
        if len(values)!=3:raise ValueError('테스트 출발점 설정은 x,y,yaw 세 값이 필요해요.')
        return Pose(x=values[0],y=values[1],yaw=values[2]).model_dump(),'test',None
    return None, 'unknown', None


def retain_reachable_region(plan, route):
    # Only general area exploration may accept a prefix; required parking
    # departure remains part of the approved plan even when its route fails.
    quantity = plan.get('photo_quantity') or {}
    fixed_total = quantity.get('scope') == 'total' or 'total' in quantity
    if (route['status']=='failed' and route.get('legs') and plan.get('source')=='user_map_region'
            and not plan.get('departure') and not fixed_total):
        count=len(route['legs']);plan['stops']=plan['stops'][:count]
        covered=set().union(*(set(s['sample_ids']) for s in plan['stops']))
        plan['unobserved_sample_ids']=sorted(set(range(len(plan['samples'])))-covered)
        plan['sample_coverage']=len(covered)/len(plan['samples'])
        route.update(status='planned',partial=True,message='갈 수 있는 구간까지만 계획했어요. 남은 부분은 아직 확인할 수 없어요.')


def destination_pin(plan):
    pin = plan.get('destination_pin') or plan.get('user_destination') or plan.get('user_target')
    if not pin:
        samples = plan.get('samples') or [(s['pose']['x'],s['pose']['y']) for s in plan['stops']]
        center = tuple(sum(values)/len(samples) for values in zip(*samples))
        pin = dict(zip(('x','y'),min(samples,key=lambda pt:(pt[0]-center[0])**2+(pt[1]-center[1])**2)))
    return {k:pin[k] for k in ('x','y')}


def destination_only(plan, quantity):
    if plan.get('views_pending_location'):
        return plan
    pending = {k:plan[k] for k in ('map_fingerprint','frame_id','target_id','target_name','source','display_revision',
                                'user_region','user_destination','user_target','observation_task') if k in plan}
    pending.update(stops=[],destination_pin=destination_pin(plan),views_pending_location=True,photo_quantity=quantity)
    if quantity:
        pending['photo_count'] = captures_per_stop(quantity,plan)
    return pending


def changed_aisle_entry(plan, previous, current):
    if not previous or not current or plan.get('travel_style') != 'straight_aisle':
        return False
    ends = [s['pose'] for s in plan['stops'] if s.get('role')!='exit']
    if len(ends)<2:
        return False
    a,b=ends[0],ends[-1]
    def entry_side(p):
        return ((p['x']-(a['x']+b['x'])/2)*(b['x']-a['x']) +
                (p['y']-(a['y']+b['y'])/2)*(b['y']-a['y']))
    return entry_side(previous)*entry_side(current)<0


async def preview_plan(manager,decision,text,start=None,route_builder=None,on_plan=None,before_static=None,compute_route=True,*,resolved_plan=None):
    catalog=manager.catalog;task=decision.get('task')
    if task not in ('inspect','photograph','navigate'):
        raise ValueError('지원하지 않는 계획 요청입니다.')
    quantity = requested_quantity(task, text) or decision.get('photo_quantity')
    start,source,node_id=await asyncio.to_thread(planning_start,manager,start)
    if decision.get('nearest'):
        from .place_clarification import nearest_destination
        decision=await asyncio.to_thread(nearest_destination,manager,decision,text)
    target=decision.get('place_id','');question=decision.get('question') or text
    if resolved_plan is not None:
        plan=copy.deepcopy(resolved_plan)
    elif target == 'described_map_location' and not decision.get('map_target'):
        from .relative_location import described_plan
        plan = await described_plan(manager,{**decision,'photo_quantity':quantity},text,start)
    elif decision.get('map_target'):
        planner=ObservationPlanner(catalog)
        if decision['map_target'].get('points'):
            plan=await asyncio.to_thread(planner.plan_region,decision['map_target'],start,question,
                                         decision.get('view_adjustment',''),photo_quantity=quantity,
                                         source_text=decision.get('source_text',''))
        else:
            plan=await asyncio.to_thread(planner.plan_destination,decision['map_target'],start,question,decision.get('view_adjustment',''),decision.get('heading_reference'),task)
        if task=='navigate':plan['observation_task']['objective']='approach_only'
        if decision.get('inferred_destination'):
            plan['target_name'] = decision['inferred_destination']['name']
            plan['inferred_destination'] = decision['inferred_destination']
            plan.setdefault('limitations', []).append('건물 주변 길에서 사용자가 확인한 추정 접근 지점입니다. 출입구 위치가 실측 검증된 것은 아닙니다.')
    elif task in ('inspect','photograph') or target.startswith('sem_'):
        plan=await asyncio.to_thread(manager.observation_plan,{**decision,'question':question,'source_text':text,'photo_quantity':quantity},start)
    else:plan=None
    if not plan:
        place=catalog.places.get(target)
        if not place or task not in place.tasks:raise ValueError('해당 요청을 지원하는 등록 목적지가 없습니다.')
        plan={'target_name':place.name,'stops':[{'pose':place.observation_pose.model_dump(),'sample_ids':[]}],
              'map_fingerprint':catalog.fingerprint,'frame_id':'map','source':'registered_place'}
        if task == 'navigate':
            from .semantic_vocabulary import entrance_labels
            note = place.note.strip()
            if note in entrance_labels(note) and note not in place.name:
                plan['target_name'] = f'{place.name} {note}'
        if task=='inspect':
            plan['observation_task']={'objective':'inspect','coverage_scope':'user_destination_view_only'}
    plan.setdefault('target_id',target)
    if task in ('inspect','photograph'):
        plan['destination_pin'] = destination_pin(plan)
    fixed_region = None
    if start is None and task in ('inspect','photograph'):
        # Stationary, full-coverage candidates have already passed the camera and
        # map checks. Select them while the text model owns the GPU. Localization
        # later supplies the approach route; the public preview remains pin-only.
        if plan.get('view_options') and plan.get('travel_style')!='straight_aisle' and not plan.get('capture_track'):
            from .view_selection import select_views
            await select_views(manager.ai,catalog,plan,question)
            fixed_region = plan
        elif plan.get('source') == 'model_map_region':
            fixed_region = plan
        plan = destination_only(plan,quantity)
    elif task in ('inspect','photograph'):
        from .parking_policy import add_departure
        plan=await asyncio.to_thread(add_departure,catalog,plan,start,question,
                                     survey=task=='inspect' and quantity is None)
        from .view_selection import select_views
        await select_views(manager.ai, catalog, plan, question, live_origin=source=='live')
        plan['photo_quantity'] = quantity
        plan['photo_count'] = captures_per_stop(quantity, plan)
    result={'request':text,'decision':decision,'start':start,'start_source':source,'start_node_id':node_id,'plan':plan,'approval':'pending',
            'execution_allowed':False,'signature':planning_signature(catalog),'route':{'status':'planning','legs':[],'message':'경로 계산 중','static_only':True}}
    if fixed_region is not None:
        result['_resolved_region'] = fixed_region
    if on_plan:on_plan(result)
    if not compute_route:
        result['approval']='destination_pending'
        result['route']={'status':'awaiting_destination','legs':[],
                         'message':'목적지 확인 후 경로를 계산합니다.','static_only':True}
        return result
    return await route_preview(manager,result,route_builder,before_static)


async def bounded_survey_approach(manager, result):
    from .view_selection import sensor_facts
    plan, route, origin = result['plan'], result['route'], result['start']
    approach = plan['transit_poses']['approach']
    join = approach[0]

    async def live_leg(start, goal):
        path = await manager.bridge.call('plan', start=start, pose=goal, preflight=True, timeout=35)
        segments = motion_segments(path or [])
        return {'path':path, 'length_m':sum(s['length_m'] for s in segments)}, segments

    def reverse_distance(parts):
        if not parts or any(p['direction'] not in ('reverse', 'forward') for p in parts):
            return math.inf
        return sum(p['length_m'] for p in parts if p['direction'] == 'reverse')

    budget = MAX_APPROACH_REVERSE_M - .2
    direct, segments = await live_leg(origin, join)
    if reverse_distance(segments) <= budget:
        legs = [direct]
    else:
        # Probe nearby turns before adding more intermediate waypoints.
        radius = sensor_facts(manager.catalog)['turn_radius_m']
        heading = origin['yaw']
        c, s = math.cos(heading), math.sin(heading)
        side = 1 if (join['y']-origin['y'])*c - (join['x']-origin['x'])*s >= 0 else -1
        def relative_pose(x, y, yaw):
            return {'x':origin['x']+c*x-s*y, 'y':origin['y']+s*x+c*y,
                    'yaw':math.remainder(heading+yaw, math.tau)}

        pivot = relative_pose(-.65*radius, 0., 0.)
        turns = [relative_pose(1.25*radius, sign*1.05*radius, sign*1.5) for sign in (-side, side)]
        candidates = [[turn] for turn in turns]
        # Revalidate recorded guide sequences from this same survey and join.
        # These are candidate poses; their old paths carry no clearance evidence.
        for mission in manager.history():
            old = mission.get('observation_plan') or {}
            if (mission.get('map_fingerprint') != plan.get('map_fingerprint')
                    or old.get('target_id') != plan.get('target_id')):
                continue
            count = old.get('forward_departure_legs', 0)
            guides = old.get('transit_poses', {}).get('approach', [])[:count]
            if (len(guides) > 1 and math.hypot(guides[-1]['x']-join['x'], guides[-1]['y']-join['y']) < .5
                    and math.hypot(guides[0]['x']-origin['x'], guides[0]['y']-origin['y']) < 8.
                    and guides[:-1] not in candidates):
                candidates.append(guides[:-1])
        candidates.extend([[pivot, turn] for turn in turns])
        for hints in candidates:
            current, remaining, legs = origin, budget, []
            for goal in [*hints, join]:
                leg, parts = await live_leg(current, goal)
                remaining -= reverse_distance(parts)
                if remaining < 0:
                    break
                legs.append(leg)
                current = goal
            else:
                approach[:0] = hints
                if hints[0] == pivot:
                    plan['precise_transit'] = True
                break
        else:
            raise ValueError('현재 장애물 지도에서 출발점과 주차장 접근로를 연결할 수 없습니다.')
    plan['forward_departure_legs'] = len(legs)
    route['legs'][:1] = legs
    for index, leg in enumerate(route['legs'], 1):
        leg['stop'] = index


async def route_preview(manager,result,route_builder=None,before_static=None,on_extended=None,restore_location=None):
    """Route to the confirmed stops without regenerating destination geometry."""
    catalog=manager.catalog;plan=result['plan']
    start,source,node_id=await asyncio.to_thread(planning_start,manager)
    previous=result.get('start')
    result.update(start=start,start_source=source,start_node_id=node_id)
    if start is None:
        result['route']={'status':'waiting_for_location','legs':[],'message':'현재 위치를 아직 확인하지 못했어요. 목적지는 유지되어 경로 계산을 다시 시도할 수 있어요.','static_only':True}
        return result
    if plan.get('views_pending_location') or changed_aisle_entry(plan,previous,start):
        located = await preview_plan(manager,result['decision'],result['request'],compute_route=False,
                                     resolved_plan=result.get('_resolved_region'))
        if located['plan'].get('views_pending_location'):
            result['route']={'status':'waiting_for_location','legs':[],'message':'촬영 지점을 정하려면 현재 위치를 다시 확인해야 해요.','static_only':True}
            return result
        plan = result['plan'] = located['plan']
        start,source = located['start'],located['start_source']
        result.update(start=start,start_source=source,start_node_id=located['start_node_id'])
        if restore_location:
            await restore_location()
            fresh,source,node_id=planning_start(manager)
            if fresh is None or changed_aisle_entry(plan,start,fresh):
                result['plan']=destination_only(plan,plan.get('photo_quantity'))
                result.update(start=fresh,start_source=source,start_node_id=node_id)
                result['route']={'status':'waiting_for_location','legs':[],'message':'출발 위치가 바뀌었어요. 촬영 방향과 경로를 다시 확인해 주세요.','static_only':True}
                return result
            start=fresh
            result.update(start=start,start_source=source,start_node_id=node_id)
    from .parking_policy import route_stops, validate_aisle_leg, retain_transit_poses
    plan.pop('transit_poses', None)
    plan.pop('forward_departure_legs', None)
    plan.pop('precise_transit', None)
    waypoints = route_stops(plan)
    try:
        if route_builder:
            result['route']=await route_builder(catalog,start,waypoints)
        elif source=='live' and manager.bridge.state.get('ready'):
            # Easy legs finish on the live planner. Only a missed leg needs a private search.
            import math
            legs=[]
            for index,stop in enumerate(waypoints):
                path=await manager.bridge.call('plan',pose=stop['pose'],start=start,timeout=None,preflight=True)
                if not path:
                    if on_extended:
                        on_extended()
                    snapshot = await manager.bridge.call('planning_costmap',timeout=20)
                    remaining = await _static_route(catalog,start,waypoints[index:],snapshot)
                    for leg in remaining['legs']:
                        leg['stop'] += index
                    remaining['legs'] = legs + remaining['legs']
                    if 'failed_stop' in remaining:
                        remaining['failed_stop'] += index
                    result['route'] = remaining
                    break
                legs.append({'stop':index+1,'path':path,'length_m':sum(math.hypot(b['x']-a['x'],b['y']-a['y']) for a,b in zip(path,path[1:]))})
                start=stop['pose']
            else:
                result['route']={'status':'planned','legs':legs,'message':'실시간 경로 계획 완료','static_only':False}
        else:result['route']=await static_route(catalog,start,waypoints,before_spawn=before_static)
        if plan.get('capture_track') and result['route']['status'] == 'planned':
            for index, leg in enumerate(result['route']['legs']):
                validate_aisle_leg(plan, index, leg['path'], waypoints)
            retain_transit_poses(plan,result['route'],waypoints)
            if (not route_builder and source == 'live' and plan.get('transit_poses', {}).get('approach')
                    and os.environ.get('CAMPUS_NAV_ODOMETRY') == 'camera'):
                await bounded_survey_approach(manager, result)
    except (ValueError,RuntimeError,asyncio.TimeoutError) as error:
        result['route']={'status':'failed','legs':[],'message':str(error) or '경로 계산기 연결을 확인하지 못했습니다.','static_only':source!='live'}
    retain_reachable_region(plan,result['route'])
    describe_route(result['route'])
    return result
