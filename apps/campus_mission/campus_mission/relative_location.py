"""Let the dialogue model locate a described region, then choose camera poses on its map."""
import asyncio
import math
import re
from types import SimpleNamespace

from shapely.geometry import Point, Polygon
from .semantic import ObservationPlanner
from .semantic_vocabulary import compact, entrance_area_requested
from .view_selection import sensor_facts, review_question

DESCRIBED = 'described_map_location'


class MapClarification(ValueError):
    """A specific, user-facing question from spatial planning."""


def description_target():
    return SimpleNamespace(id=DESCRIBED, name='자연어로 설명한 지도 위치', aliases=[], category='map_area',
        parent_id='', tasks=['inspect','photograph','navigate'], note='등록된 시설 자체가 아닌 상대 위치·구간·지도 구역. 지도에서 추론해 제안')


def ground_relative_target(decision, text, places, catalog):
    """A named reference in a metric displacement is not the destination."""
    if decision['task'] not in ('inspect','photograph','navigate') or decision.get('nearest'):
        return decision
    if not any(p.id == DESCRIBED for p in places):
        return decision
    chosen = next((p for p in places if p.id == decision.get('place_id')), None)
    if chosen is None or chosen.id == DESCRIBED:
        return decision
    request = compact(text)
    offset = re.search(r'(?:방향|쪽)(?:으로|로)?(?:약)?\d+(?:\.\d+)?(?:미터|m)(?:떨어진|간|앞|지점|거리|만큼)|'
                       r'\d+(?:\.\d+)?(?:미터|m)떨어진(?:지점|곳|구간)|사이(?:의)?(?:중간|중앙)지점',request)
    if not offset:
        return decision
    references = {compact(name) for name in landmarks(catalog) if compact(name) in request[:offset.start()]}
    if not any(compact(alias) in references for alias in (chosen.name, *chosen.aliases)):
        return decision
    return {**decision, 'place_id':DESCRIBED, 'question':text, 'reply':''}


def display_axes(catalog):
    angle = catalog.origin[2]+math.radians(catalog.display.get('rotation_deg',0))
    return math.cos(angle),math.sin(angle)


def landmarks(catalog):
    co,si = display_axes(catalog)
    points = {p['name']:(p['x'],p['y']) for p in catalog.display.get('labels',[])}
    labeled = {''.join(name.split()) for name in points}
    for p in catalog.places.values():
        if not any(''.join(n.split()) in labeled for n in [p.name,*p.aliases]):
            points[p.name] = (p.observation_pose.x,p.observation_pose.y)
    return {name:[round(co*x+si*y,1),round(-si*x+co*y,1)] for name,(x,y) in points.items()}


def local_grid(catalog, center, radius):
    planner = ObservationPlanner(catalog)
    co,si = display_axes(catalog)
    regions = [(r['kind'],Polygon(r['points'])) for r in catalog.display.get('regions',[])]
    points = []
    # Sample the requested window, keeping the data within the local context.
    for ix in range(-4,5):
        for iy in range(-4,5):
            dx,dy = ix*radius/4, iy*radius/4
            u,v = center[0]+dx,center[1]+dy
            x,y = co*u-si*v,si*u+co*v
            if planner.free(x,y):
                kinds = [kind for kind,polygon in regions if polygon.covers(Point(x,y))]
                if any(k in ('building','context_building','planter','landscape_obstacle') for k in kinds):
                    continue
                bearings = []
                for k in range(8):
                    angle = k*math.pi/4
                    right,up = 3*math.cos(angle),3*math.sin(angle)
                    if planner.visible((x,y),(x+co*right-si*up,y+si*right+co*up)):
                        bearings.append(k)
                # A point described by the user can lie between compass
                # bearings. Offer exact aim at it when it is optically usable.
                target = [co*center[0]-si*center[1],si*center[0]+co*center[1]]
                if 1.5<=math.hypot(dx,dy)<=8 and planner.visible((x,y),target):
                    bearings.append(8)
                if bearings:
                    points.append({'xy':[x,y],'offset':[round(dx,1),round(dy,1)],'headings':bearings,
                                   'center_target':target,'surface':kinds[-1] if kinds else 'known_free'})
    return planner,points


def validate_views(catalog, grid, proposal, task, question, name):
    planner,points = grid
    selections = proposal['views']
    if not isinstance(selections,list) or not 1<=len(selections)<=8:
        raise ValueError('지도에서 살펴볼 위치가 필요해요.')
    co,si = display_axes(catalog)
    stops,samples = [],[]
    used = set()
    for item in selections:
        key = item['position']
        if type(key) is not int or not 1<=key<=len(points) or key in used:
            raise ValueError('서로 다른 지도 후보를 골라야 해요.')
        used.add(key)
        x,y = points[key-1]['xy']
        direction = item['look']
        if type(direction) is not int or direction not in points[key-1]['headings']:
            raise ValueError('이 위치에서 시야가 확보된 방향 중 하나를 선택해야 해요.')
        dx,dy = 3*math.cos(direction*math.pi/4),3*math.sin(direction*math.pi/4)
        view = [x+co*dx-si*dy,y+si*dx+co*dy]
        if direction==8:
            view = points[key-1]['center_target']
        if task!='navigate' and (not 1.5<=math.dist((x,y),view)<=8 or not planner.visible((x,y),view)):
            raise ValueError('선택한 방향은 카메라 거리 또는 시야 조건을 충족하지 않아요.')
        reference = {'samples':[view],'references':[]}
        check = planner.plan_destination({'x':x,'y':y},question=question,reference=reference,task_type=task)
        stop = check['stops'][0]
        stops.append({**stop,'sample_ids':[len(samples)] if task!='navigate' else []})
        samples.append(view)
    if task=='navigate' and len(stops)!=1:
        raise ValueError('이동 목적지 한 곳을 선택해 주세요.')
    result = {'target_id':'map_target','target_name':name,'source':'model_map_region','display_revision':catalog.display.get('revision'),'frame_id':'map',
              'map_fingerprint':catalog.fingerprint,'samples':samples,'stops':stops,'sample_coverage':1.,
              'observation_task':{'relation':'model_region','objective':task,'references':[],
                    'minimum_camera_distance_m':1.5,'max_camera_distance_m':8.,'coverage_scope':'mapped_visible_area_only'},
              'view_selection':{'reply':proposal['reply']}, 'limitations':[]}
    if proposal.get('mode')=='pass':
        if task=='navigate' or len(stops)!=2:
            raise ValueError('연속 관찰은 직선의 시작점과 끝점 두 곳을 선택해야 해요.')
        a,b = (s['pose'] for s in stops)
        length = math.hypot(b['x']-a['x'],b['y']-a['y'])
        yaw = math.atan2(b['y']-a['y'],b['x']-a['x'])
        if any(abs(math.atan2(math.sin(s['pose']['yaw']-yaw),math.cos(s['pose']['yaw']-yaw)))>.25 for s in stops):
            raise ValueError('고정 카메라로 직선 통과 중 해당 대상을 볼 수 없어요. 정차 관찰이나 진행 방향과 맞는 시선을 골라 주세요.')
        for i in range(math.ceil(length/.25)+1):
            t = min(1,i*.25/length)
            if not planner.free(a['x']+(b['x']-a['x'])*t,a['y']+(b['y']-a['y'])*t):
                raise ValueError('두 촬영점을 잇는 직선에 통과할 공간이 부족해요.')
        result.update(capture_mode='on_route',travel_style='straight_pass',capture_track={'length_m':length})
    return result


def ground_views(grid, start, question, name, quantity, detail, target=None):
    from .observation_task import ObservationTask
    from .semantic import Geometry

    planner, points = grid
    positions = [tuple(p['xy']) for p in points]
    samples = [target] if target is not None else positions
    feature = SimpleNamespace(id='map_target', name=name, kind='landmark', revision=0,
                              geometry=Geometry(type='Point', points=[samples[0]]),
                              uncertainty_m=.5, evidence=[])
    limit = 8
    minimum = 1
    if quantity and 'total' in quantity:
        minimum = limit = quantity['total'] // quantity['count']
    elif quantity and quantity['scope']=='total':
        limit = quantity['count']
    task = ObservationTask([feature], samples, [0.]*len(samples), 'model_point' if target is not None else 'model_area', 'inspect',
                           4. if detail=='fine_detail' else 8., minimum, question,
                           coverage_scope='mapped_visible_area_only')
    plan = planner._plan_task(feature, task, start, allow_partial=target is None, candidate_positions=positions,
                              min_stop_separation=2., max_views=limit)
    plan['observation_task']['references'] = []
    plan['limitations'].append('추정한 영역 안의 확인된 지면 표본을 기준으로 계산한 시야입니다.')
    return plan


async def described_plan(manager, decision, utterance, start=None):
    ai,catalog = manager.ai, manager.catalog
    places = landmarks(catalog)
    question = decision.get('question') or utterance
    facts = {'request':utterance,'objective':question,'map_landmarks':places,'vehicle_camera':sensor_facts(catalog)}
    co,si = display_axes(catalog)
    angle = catalog.origin[2]
    corners = []
    for dx in (0,catalog.width*catalog.resolution):
        for dy in (0,catalog.height*catalog.resolution):
            x = catalog.origin[0]+dx*math.cos(angle)-dy*math.sin(angle)
            y = catalog.origin[1]+dx*math.sin(angle)+dy*math.cos(angle)
            corners.append([round(x*co+y*si,1), round(-x*si+y*co,1)])
    facts['map_bounds'] = [[min(c[i] for c in corners),max(c[i] for c in corners)] for i in (0,1)]
    coord = {'type':'number'}
    def schema(properties):
        return {'type':'object','properties':properties,'required':list(properties),'additionalProperties':False}
    places['지도 중앙'] = [(lo+hi)/2 for lo,hi in facts['map_bounds']]
    names = {'type':'string','enum':list(places)}
    window = await ai.map_proposal(facts, schema({'located':{'type':'boolean'},'reference':names,
        'extent':{'type':'string','enum':['point','target_point','area','corridor']},'toward':names,'fraction':{'type':'number','minimum':0,'maximum':1},'along_m':coord,'right_offset_m':coord,
        'up_offset_m':coord,'radius_m':coord,'image_detail':{'type':'string','enum':['overview','fine_detail']},'name':{'type':'string'},'reply':{'type':'string'}}),
        '요청의 위치를 지도에서 추론하세요. reference에서 toward까지 선분의 어느 비율(fraction)인지 선택하고 '
        '거기서 지도 오른쪽·위쪽으로 더할 변위(m)를 정하세요. 중간은 0.5, 한 기준점이면 같은 이름 두 개와 0이에요. '
        'A에서 B 방향으로 N미터면 reference=A, toward=B, fraction=0, along_m=N, 나머지 변위=0이에요. along_m는 명시한 거리만, 그 외에는 0이에요. '
        '그 지점 자체를 보려면 target_point, 그곳에 서서 다른 방향을 보거나 이동하려면 point, 주변 여러 곳을 살피면 area, 한 통로를 따라 이동 촬영하면 corridor예요. '
        '작은 글씨·세부 식별은 fine_detail, 전반적인 통행이나 물체 확인은 overview예요. '
        '탐색 중심에서 살펴볼 반폭 radius_m를 2~80m로 고르세요. 정확한 이름·등록 지점이 없어도 지도 단서로 추정 가능해요. '
        '기준 단서조차 없으면 located=false와 필요한 단서 하나를 묻는 reply를 주세요. name은 짧은 한국어 위치 설명이에요.')
    if window.get('located') is not True:
        raise MapClarification(window.get('reply') or '지도에서 기준이 될 위치를 알려 주세요.')
    a,b = places.get(window.get('reference')),places.get(window.get('toward'))
    t = window.get('fraction')
    offsets = [window.get('right_offset_m'),window.get('up_offset_m')]
    if (not a or not b or type(t) not in (float,int) or not 0<=t<=1 or
            any(type(v) not in (float,int) or not math.isfinite(v) for v in offsets)):
        raise MapClarification('요청한 위치를 어느 지도 표시를 기준으로 찾으면 될까요?')
    center = [x+t*(y-x)+offset for x,y,offset in zip(a,b,offsets)]
    along = window.get('along_m', 0)
    if type(along) not in (float,int) or not math.isfinite(along) or (along and a == b):
        raise MapClarification('거리를 잴 출발 위치와 방향을 알려 주세요.')
    if along:
        length = math.dist(a,b)
        center = [v + along*(y-x)/length for v,x,y in zip(center,a,b)]
    radius = window.get('radius_m')
    if (any(type(v) not in (int,float) or not math.isfinite(v) for v in [*center,radius]) or
            not 2<=radius<=80 or not isinstance(window.get('name'),str) or not window['name'].strip()):
        raise MapClarification('요청한 구역의 중심과 범위를 현재 지도에서 확인할 수 없어요.')
    extent = window.get('extent', 'point')
    if extent in ('point','target_point') and entrance_area_requested(utterance):
        extent = 'area'
    target_point = extent == 'target_point' and decision['task'] != 'navigate'
    grid = await asyncio.to_thread(local_grid,catalog,center,6. if target_point else radius)
    points = grid[1]
    if not points:
        raise MapClarification('설명한 구역 안에 차체가 설 수 있는 지도 지점이 없어요. 인근의 다른 구간을 알려 주세요.')
    if (extent == 'area' or target_point) and decision['task'] != 'navigate':
        detail = window.get('image_detail','overview')
        subject = [co*center[0]-si*center[1], si*center[0]+co*center[1]]
        try:
            plan = await asyncio.to_thread(ground_views,grid,start,question,window['name'][:80],
                                           decision.get('photo_quantity'),detail,subject if target_point else None)
        except ValueError as error:
            raise MapClarification(f'{window["name"]}에서 요청한 대상을 볼 위치를 확인하지 못했어요. {error}') from error
        plan.update(source='model_map_region', display_revision=catalog.display.get('revision'),
                    image_detail=detail, destination_pin=dict(zip(('x','y'),subject)),
                    view_selection={'model':ai.llm,'reply':review_question(window.get('reply')) or review_question(decision.get('reply'))})
        return plan
    # Prefer the requested centre, then distribute the remaining candidates
    # over the window. Keep room for the operator's question on a 2K-token model.
    points.sort(key=lambda p:math.hypot(*p['offset']))
    pool = list(points)
    points[:] = [pool.pop(0)]
    while pool and len(points)<20:
        best = max(range(len(pool)),key=lambda i:min(math.dist(pool[i]['xy'],p['xy']) for p in points))
        points.append(pool.pop(best))
    facts.pop('map_landmarks')
    facts.pop('map_bounds')
    facts.update(extent=window.get('extent'),region=window['name'],center=center, requested_quantity=decision.get('photo_quantity'),
                 positions=[[i+1,*p['offset'],p['surface'],p['headings']] for i,p in enumerate(points)])
    view = schema({'position':{'type':'integer','minimum':1,'maximum':len(points)},'look':{'type':'integer','minimum':0,'maximum':8}})
    point_only = extent in ('target_point','point') or decision['task']=='navigate'
    passes = []
    if not point_only and not decision.get('photo_quantity'):
        for i,a in enumerate(points):
            for j,b in enumerate(points):
                if i==j:
                    continue
                dx,dy = (end-start for start,end in zip(a['xy'],b['xy']))
                angle = math.atan2(dy,dx)-math.atan2(si,co)
                direction = round(angle/(math.pi/4)) % 8
                delta = angle-direction*math.pi/4
                if abs(math.atan2(math.sin(delta),math.cos(delta)))>.20 or any(direction not in v['headings'] for v in (a,b)):
                    continue
                steps = math.ceil(math.hypot(dx,dy)/.25)
                if all(grid[0].free(a['xy'][0]+dx*k/steps,a['xy'][1]+dy*k/steps) for k in range(1,steps)):
                    passes.append([i+1,j+1,direction])
    if passes:
        facts['valid_pass_start_end_look'] = sorted(passes,key=lambda pair:-math.dist(points[pair[0]-1]['xy'],points[pair[1]-1]['xy']))[:12]
    spec = schema({'image_detail':{'type':'string','enum':['overview','fine_detail']},'mode':{'type':'string','enum':['stops','pass'] if passes else ['stops']},'views':{'type':'array','minItems':1,'maxItems':1 if point_only and not decision.get('photo_quantity') else min(8,len(points)),'items':view},
                   'reply':{'type':'string','maxLength':150}})
    guidance = ('요청의 관찰 목적을 기준으로 정차 위치 한 곳 또는 여러 곳(stops), 직선 통과(pass)를 직접 선택하세요. '
        'positions는 번호, 구역 중심에서 오른쪽·위쪽 변위(m), 지면 종류, 가능한 시선 번호예요. look은 0=오른쪽, 2=위, 4=왼쪽, 6=아래인 8방향이고, 8은 요청한 중심을 정확히 바라보는 시선이에요. 중심 부근 요청은 중심에 가장 가까운 후보부터 검토하세요. '
        'pass는 valid_pass_start_end_look 목록의 시작·끝·공통 시선 조합만 사용하세요. '
        '카메라 거리는 1.5~8m예요. pass는 시작과 끝 두 곳에서 전방 카메라가 진행 방향을 봐야 해요. '
        '큰 물체나 전반적인 상황은 overview, 작은 글씨나 표식처럼 세밀한 식별이 필요하면 fine_detail이에요. '
        '한 지점을 요청하면 한 곳, 영역을 요청하면 범위를 대표할 서로 다른 위치를 골라요. 이동만 부탁하면 목적지 한 곳이에요. reply에는 좌표·번호·수치 없이 지도 위치가 맞는지 짧게 물으세요.')
    for attempt in range(2):
        proposal = await ai.map_proposal(facts,spec,guidance)
        try:
            plan = await asyncio.to_thread(validate_views,catalog,grid,proposal,decision['task'],question,window['name'][:80])
        except (ValueError, KeyError, TypeError) as error:
            if attempt:
                raise MapClarification('제안한 위치에서 요청한 방향을 볼 수 없어요. 다른 접근 방향을 알려 주세요.') from error
            spec['properties']['mode']['enum'] = ['stops']
            facts['invalid_geometry'] = str(error)
            guidance += ' 앞 제안은 검사를 통과하지 못했어요. 이번에는 stops로 필요한 위치와 각 위치에서 가능한 시선만 골라 주세요.'
            continue
        if proposal.get('image_detail') in ('overview','fine_detail'):
            plan['image_detail'] = proposal['image_detail']
        plan['view_selection']['model'] = ai.llm
        plan['view_selection']['reply'] = review_question(proposal['reply']) or review_question(decision.get('reply'))
        return plan
