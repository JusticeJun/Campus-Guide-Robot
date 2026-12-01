"""Conservative parking exclusion and an explicit departure before analysis.

Display-derived outlines can only enlarge exclusion zones; they never establish
traversable ground or surveyed exits. Every destination still needs map clearance
and route validation. The margin is a policy buffer, not a measured uncertainty.
"""
import copy
import math
import re

from shapely.geometry import Point, Polygon
from .catalog import Pose
from .path_motion import MAX_APPROACH_REVERSE_M, motion_segments


EXIT_ERROR = '주차장을 나온 뒤 머무를 곳까지 길을 정하지 못했어요. 주차장 밖의 넓은 지점을 알려주시면 함께 확인해 볼게요.'


def parking_zones(catalog):
    return [{'id': f.id, 'revision': f.revision, 'points': f.geometry.points,
             'buffer_m': max(2., (f.uncertainty_m or 0.) + 1.) if f.status == 'verified' else 8.,
             'boundary_verified': f.status == 'verified'}
            for f in catalog.semantic.features()
            if f.status != 'rejected' and f.kind == 'parking' and f.geometry and f.geometry.type == 'Polygon']


def _exclusion_areas(zones):
    return [Polygon(zone['points']).buffer(zone['buffer_m']) for zone in zones]


def _outside_areas(areas, pose):
    point = Point(pose['x'], pose['y'])
    return all(not area.covers(point) for area in areas)


def outside(zones, pose):
    return bool(pose) and _outside_areas(_exclusion_areas(zones), pose)


def needs_departure(catalog, plan, question=''):
    features = catalog.semantic.features()
    ids = {r['id'] for r in plan.get('observation_task', {}).get('references', [])}
    ids.add(plan.get('target_id'))
    resolved = [f for f in features if f.id in ids]
    ids.update(f.parent_id for f in resolved if f.parent_id)
    if any(f.id in ids and f.kind in ('parking', 'parking_section') for f in features):
        return True
    zones = parking_zones(catalog)
    # A parking lot named as a landmark ("주차장 끝 흡연부스") does not
    # turn an observation outside it into a parking survey.
    return (not resolved and bool(re.search(r'주차|parking', question, re.I))) or any(
        Polygon(z['points']).covers(Point(s['pose']['x'], s['pose']['y']))
        for z in zones for s in plan['stops'])


def plan_aisle_survey(planner, plan, zones, start=None):
    """Extend the measured aisle only over contiguous footprint-clear map cells."""
    if plan.get('travel_style') != 'straight_aisle':
        if len(plan['observation_task'].get('references', [])) > 1:
            raise ValueError('이 주차열을 한 방향으로 통과할 직선 구간을 찾지 못했어요. 지도에서 살펴볼 구간을 좁혀 주세요.')
        return
    zone = next((z for z in zones if z['id'] == plan['target_id']), None)
    if not zone:
        return
    stops = plan['stops']
    footprint = Polygon(zone['points'])
    for index, sign in ((0, -1), (-1, 1)):
        pose = stops[index]['pose']
        dx, dy = math.cos(pose['yaw']), math.sin(pose['yaw'])
        limit = footprint.length
        if sign < 0 and start and footprint.covers(Point(start['x'], start['y'])):
            sx, sy = pose['x']-start['x'], pose['y']-start['y']
            ahead = sx*dx + sy*dy
            if (ahead >= 0 and abs(sx*dy-sy*dx) <= .9
                    and abs(math.remainder(start['yaw']-pose['yaw'], math.tau)) <= .35):
                # Already entering the aisle. Keep the first guide ahead of
                # the rover; every measured observation remains in the plan.
                limit = min(limit, max(0., ahead-1.))
        distance = .25
        last = None
        while distance <= limit:
            x, y = pose['x'] + sign*distance*dx, pose['y'] + sign*distance*dy
            if not footprint.covers(Point(x, y)) or not planner.free(x, y):
                break
            last = {'x': x, 'y': y, 'yaw': pose['yaw']}
            distance += .25
        if last and distance > 2.:
            endpoint = {'pose': last, 'sample_ids': []}
            if sign < 0:
                stops.insert(0, endpoint)
            else:
                stops.append(endpoint)

    first, last = stops[0]['pose'], stops[-1]['pose']
    plan['capture_track'] = {'length_m': math.hypot(first['x']-last['x'], first['y']-last['y'])}


def retain_transit_poses(plan, route, waypoints):
    """Keep short approach/exit legs on the curvature-checked preview path."""
    if not plan.get('capture_track') or route.get('status') != 'planned':
        return
    legs = route['legs']
    if len(legs) != len(waypoints):
        return
    revised = []
    for index, (leg, waypoint) in enumerate(zip(legs, waypoints)):
        transit = 'approach' if index == 0 else 'departure' if waypoint.get('role') == 'exit' else None
        path = leg['path']
        if not transit or leg['length_m'] <= 20. or len(path) < 3:
            revised.append(leg)
            continue
        # Equally spaced by path length, including detours and reverse travel.
        # Retain the actual planner heading at each cut.
        cuts = math.ceil(leg['length_m'] / 20.)
        interval = leg['length_m'] / cuts
        distance = previous_cut = 0.
        begin = 0
        guides = []
        for end, (a,b) in enumerate(zip(path,path[1:]), 1):
            distance += math.hypot(b['x']-a['x'], b['y']-a['y'])
            if end < len(path)-1 and distance >= interval*(len(guides)+1) and len(guides)<cuts-1:
                guides.append(b)
            elif end < len(path)-1:
                continue
            revised.append({'path':path[begin:end+1], 'length_m':distance-previous_cut})
            begin, previous_cut = end, distance
        if guides:
            plan.setdefault('transit_poses', {})[transit] = guides
    for index, leg in enumerate(revised, 1):
        leg['stop'] = index
    route['legs'] = revised


def valid_departure_motion(path):
    segments = motion_segments(path)
    return (bool(segments) and all(s['direction'] in ('forward', 'reverse') for s in segments)
            and sum(s['length_m'] for s in segments if s['direction'] == 'reverse')
            <= MAX_APPROACH_REVERSE_M + 1e-6)


def route_stops(plan):
    stops = plan['stops']
    if not plan.get('capture_track'):
        return stops
    # The curvature planner otherwise rounds long straight aisle legs into
    # the open lane. Via poses guide the same single NavigateThroughPoses goal.
    transit = plan.get('transit_poses', {})
    result = [{'pose':p,'role':'approach_via'} for p in transit.get('approach', [])]
    result.append(stops[0])
    for previous,stop in zip(stops,stops[1:]):
        if stop.get('role')!='exit':
            a,b = previous['pose'],stop['pose']
            length = math.hypot(b['x']-a['x'],b['y']-a['y'])
            count = math.ceil(length/3.)
            for i in range(1,count):
                pose = {k:a[k]+(b[k]-a[k])*i/count for k in ('x','y')}
                result.append({'pose':{**pose,'yaw':a['yaw']},'role':'via'})
        else:
            result.extend({'pose':p,'role':'exit_via'} for p in transit.get('departure', []))
        result.append(stop)
    return result


def validate_aisle_leg(plan, index, path, waypoints=None):
    """Reject a detour or reverse traversal between reviewed survey waypoints."""
    if index < plan.get('forward_departure_legs', 0):
        if not valid_departure_motion(path):
            raise ValueError('실시간 출발 경로의 진행 방향이 불명확하거나 구간 후진 거리가 2m를 넘습니다.')
    if not plan.get('capture_track') or index == 0:
        return
    waypoints = waypoints or route_stops(plan)
    if waypoints[index].get('role') in ('exit','exit_via','approach_via') or waypoints[index-1].get('role') == 'approach_via':
        return
    a, b = (waypoints[i]['pose'] for i in (index-1, index))
    dx, dy = b['x']-a['x'], b['y']-a['y']
    length = math.hypot(dx, dy)
    progress = 0.
    for p in path:
        x, y = p['x']-a['x'], p['y']-a['y']
        along = (x*dx + y*dy)/length
        if abs(x*dy-y*dx)/length > .9 or along < progress-.4 or along > length+.4:
            raise ValueError('현재 경로로는 주차열을 한 방향으로 한 번에 통과하기 어려워요. 구간과 통행 상태를 확인해 주세요.')
        progress = max(progress, along)


def add_departure(catalog, plan, start=None, question='', *, survey=False):
    if not needs_departure(catalog, plan, question):
        return plan
    from .semantic import ObservationPlanner
    zones = parking_zones(catalog)
    if not zones:
        raise ValueError(EXIT_ERROR)
    planner = ObservationPlanner(catalog)
    result = copy.deepcopy(plan)
    if survey and plan.get('observation_task', {}).get('objective') == 'availability':
        plan_aisle_survey(planner, result, zones, start)
    last = result['stops'][-1]['pose']
    # Prefer continuing along the aisle; also consider broad spaces on either
    # side and the known start. A free endpoint alone never authorizes travel.
    candidates = []
    for angle in (0., -.35, .35, -.7, .7, -1.57, 1.57, math.pi):
        yaw = last['yaw'] + angle
        for distance in range(3, 85, 2):
            candidates.append({'x': last['x'] + distance*math.cos(yaw),
                               'y': last['y'] + distance*math.sin(yaw), 'yaw': yaw})
    if start:
        candidates.append({**start, 'yaw': math.atan2(start['y']-last['y'], start['x']-last['x'])})
    areas = _exclusion_areas(zones)
    exit_margin = .25 if result.get('capture_track') else 0.
    usable = []
    for p in candidates:
        if not planner.free(p['x'], p['y']):
            continue
        point = Point(p['x'], p['y'])
        if any(area.distance(point) <= exit_margin for area in areas):
            continue
        u, v = catalog.world_to_pixel(Pose(**p))
        clearance = float(planner.clearance[int(round(v)), int(round(u))])
        if clearance < 1.5:
            continue
        turn = abs(math.atan2(math.sin(p['yaw']-last['yaw']), math.cos(p['yaw']-last['yaw'])))
        usable.append((math.dist((p['x'],p['y']), (last['x'],last['y'])) + turn*8 - min(clearance,3), p))
    if not usable:
        raise ValueError(EXIT_ERROR)
    usable.sort(key=lambda v: v[0])
    for stop in result['stops']:
        stop['role'] = 'observe'
    result['stops'].append({'pose': usable[0][1], 'sample_ids': [], 'role': 'exit', 'capture': False})
    if plan.get('source') != 'model_map_region' or plan.get('capture_mode') == 'on_route':
        result['capture_mode'] = 'on_route'
    result['departure'] = {'required': True, 'zones': zones, 'analysis_after_exit': True,
                           'boundary_verified': all(z['boundary_verified'] for z in zones)}
    result.setdefault('limitations', []).append('주차장 표시 경계에 여유를 둔 제외 범위 밖으로 이동한 뒤 분석합니다. 표시 경계는 현장 측량 경계가 아닐 수 있습니다.')
    return result


def validate_departure(catalog, plan, question=''):
    if not needs_departure(catalog, plan, question):
        return
    zones = parking_zones(catalog)
    last = plan['stops'][-1]
    if not zones or not plan.get('departure', {}).get('required') or last.get('role') != 'exit' or last.get('capture') is not False or not outside(zones, last['pose']):
        raise ValueError(EXIT_ERROR)


def confirm_departure(catalog, plan, state):
    """Fail closed at runtime; do not run VLM just because Nav2 says succeeded."""
    if not plan.get('departure', {}).get('required'):
        return
    pose = state.get('pose')
    zones = parking_zones(catalog)
    goal = plan['stops'][-1]['pose']
    if not state.get('map_match') or not zones or not outside(zones, pose) or math.dist((pose['x'],pose['y']), (goal['x'],goal['y'])) > .25:
        raise RuntimeError('주차장 밖 도착을 확인하지 못해서 사진 분석을 시작하지 않았어요.')
