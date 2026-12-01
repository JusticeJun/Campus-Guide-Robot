"""Typed evidence for yes/no questions about a parking row or café at capture time."""
import json
import math
import re
import sqlite3

from .dialogue_grounding import observation_objective, request_scope
from .semantic_vocabulary import compact


CAFE = {
    'serving_customer': '촬영 당시 손님을 응대하는 모습이 보여 영업 중으로 확인했어요.',
    'likely_open': '촬영 당시 카페는 영업 중으로 보여요.',
    'likely_closed': '촬영 당시 카페는 영업을 하지 않는 것으로 보여요.',
    'unclear': '사진을 찍은 시점에 영업 중이었는지는 확인하기 어려워요.',
}
CAFE_INSTRUCTIONS = (
    'Inspect the image from the camera viewpoint. First decide whether interior details are actually resolvable '
    'through the windows, the storefront is too distant/obscured, or a lowered shutter blocks the entrance. '
    'Then classify the lighting, activity and furnishings INSIDE the cafe. Exclude pedestrians outside and reflections. '
    'Ready seating means you can distinguish tables and chairs arranged for customers inside. '
    'Use unclear for details you cannot distinguish. Report only the visual categories.'
)
CAFE_CUES = {
    'view': {'interior_details_visible': '', 'distant_or_obscured': '',
             'shuttered_entrance': '출입구를 가로막은 셔터가 내려와 있어요.'},
    'lighting': {
        'interior_lit': '실내 조명이 켜져 있어요.',
        'interior_dark': '실내가 어두워요.',
        'not_visible': '',
    },
    'activity': {
        'seated_patrons': '실내 테이블에 앉아 있는 사람이 보여요.',
        'customer_being_served': '직원이 손님을 응대하는 모습이 보여요.',
        'no_visible_person': '', 'unclear': '',
    },
    'setup': {
        'active_counter_display': '실내 카운터나 안내 화면이 켜져 있어요.',
        'arranged_seating': '테이블과 의자가 놓여 있어요.',
        'stacked_furniture': '실내 가구가 한쪽에 포개져 있어요.',
        'unclear': '',
    },
}


def measure_cafe_frontage(catalog, plan, photo):
    """Assess the image viewpoint of a surveyed café entrance at capture time."""
    task = plan.get('observation_task', {})
    references = task.get('references') or []
    ids = photo.get('sample_ids')
    pose = photo.get('pose')
    if (not ids or not pose or len(references) != 1 or plan.get('frame_id') != 'map'
            or plan.get('map_fingerprint') != catalog.fingerprint or task.get('relation') not in ('target', 'objects')):
        return None
    reference = references[0]
    try:
        with catalog.semantic.connect() as db:
            row = db.execute('SELECT body FROM features WHERE id=? AND revision=?',
                             (reference['id'], reference['revision'])).fetchone()
            if not row:
                return None
            feature = json.loads(row[0])
            if feature['kind'] != 'entrance' or feature['status'] != 'verified' or feature['geometry']['type'] != 'LineString':
                return None
            parent = db.execute('SELECT body FROM features WHERE id=?', (feature['parent_id'],)).fetchone()
            if not parent or json.loads(parent[0])['kind'] != 'cafe':
                return None
            row = db.execute("SELECT value FROM metadata WHERE key='camera_model'").fetchone()
            if not row:
                return None
            camera = json.loads(row[0])
        samples = plan['samples']
        if len(set(ids)) < 2 or not all(type(i) is int and 0 <= i < len(samples) for i in ids):
            return None
        from shapely.geometry import LineString, Point
        line = LineString(feature['geometry']['points'])
        points = [samples[i] for i in ids]
        if any(line.distance(Point(p)) >= .01 for p in points):
            return None
        yaw = pose['yaw']
        mount = camera['camera_to_base']
        x = pose['x'] + math.cos(yaw)*mount[0][3] - math.sin(yaw)*mount[1][3]
        y = pose['y'] + math.sin(yaw)*mount[0][3] + math.cos(yaw)*mount[1][3]
        yaw += math.atan2(mount[1][2], mount[0][2])
        width, fx, cx = camera['width'], camera['fx'], camera['cx']
        ranges = [math.dist((x, y), p) for p in points]
        nearest = min(ranges)
        near = task.get('minimum_camera_distance_m', 1.5)
        far = task['max_camera_distance_m']
        if not (0 < near < far and width > 0 and fx > 0 and 0 < cx < width
                and all(math.isfinite(v) for v in (x, y, yaw, nearest, near, far, width, fx, cx))):
            return None
        pixels = []
        for px, py in points:
            forward = math.cos(yaw)*(px-x) + math.sin(yaw)*(py-y)
            if forward <= 0:
                return {'range_m': round(nearest, 2), 'horizontal_fraction': 0., 'within_view': False}
            left = -math.sin(yaw)*(px-x) + math.cos(yaw)*(py-y)
            pixels.append(cx - fx*left/forward)
        span = max(0., min(width, max(pixels)) - max(0., min(pixels))) / width
        within = near <= nearest and max(ranges) <= far and min(pixels) >= 0 and max(pixels) <= width and span > 0
        return {'range_m': round(nearest, 2), 'horizontal_fraction': round(span, 3), 'within_view': within}
    except (ArithmeticError,IndexError,KeyError,TypeError,ValueError,sqlite3.Error):
        return None


def cafe_result(data, frontage=None):
    cues = []
    for key, options in CAFE_CUES.items():
        value = data[key]
        if not isinstance(value, str) or value not in options:
            raise ValueError('카페 사진의 관찰 항목이 올바르지 않습니다.')
        if options[value]:
            cues.append(options[value])
    view, lighting, activity, setup = (data[key] for key in ('view', 'lighting', 'activity', 'setup'))
    active = activity in ('seated_patrons', 'customer_being_served')
    measured = frontage.get('within_view') if isinstance(frontage, dict) else None
    limits = []
    if measured is False:
        basis = 'unclear'
        cues = [CAFE_CUES['lighting'][lighting]] if lighting == 'interior_lit' else []
    elif view == 'shuttered_entrance':
        basis = 'likely_closed'
        cues = [CAFE_CUES['view'][view]]
    elif view == 'distant_or_obscured' or lighting == 'not_visible':
        basis = 'unclear'
        cues = [CAFE_CUES['lighting'][lighting]] if lighting == 'interior_lit' else []
    elif activity == 'customer_being_served':
        basis = 'serving_customer'
    elif lighting == 'interior_lit' and (active or setup == 'active_counter_display' or
                                         (measured is True and setup == 'arranged_seating')):
        basis = 'likely_open'
    elif lighting == 'interior_dark' and setup == 'stacked_furniture' and not active:
        basis = 'likely_closed'
    else:
        basis = 'unclear'
    if basis == 'unclear':
        limits = (['촬영한 출입부가 계획에서 확인한 거리나 시야 범위를 벗어나 실내 활동을 구분하기 어려워요.']
                  if measured is False else ['보이는 단서만으로는 손님을 받고 있었는지 구분하기 어려워요.'])
    if basis in ('likely_open', 'likely_closed'):
        limits = ['촬영 당시 보이는 실내 상황을 바탕으로 판단했어요.']
    return {'verdict': 'uncertain' if basis == 'unclear' else 'observed', 'basis': basis,
            'summary': CAFE[basis], 'evidence': cues, 'limitations': limits}


def report_subject(question, place):
    """The manager may append coverage limitations to the user's request."""
    subjects = set()
    for clause in re.split(r'[.!?。？！\n]+', request_scope(question)):
        text = compact(re.split(r'말고|아니라|대신(?:에)?|빼고', clause)[-1])
        if not text or re.search(r'(?:추정|판단|확인)하지(?:마|말)', text):
            continue
        context = compact(place) + text
        cafe_status = '카페' in context and re.search(r'영업|문(?:을|이)?열었|문(?:을|이)?닫았', text)
        if re.search(r'영업시간|운영시간|몇시|읽어|메뉴|전화번호|쓰레기|막혔|막힌|막힘|막혀|몇(?:대|개|칸|자리)|총(?:개수|수량)|벤치|흡연부스|(?:표지|팻말|문구|안내문|간판|글씨).*(?:보이|보여|붙|적혀|쓰여|있)', text):
            return None
        if re.search(r'의자|좌석|앉을', text) and (not cafe_status or
                re.search(r'몇|자리(?:가|는|도)?있|남은자리|빈(?:자리|좌석)|앉을수', text)):
            return None
        if cafe_status:
            subjects.add('cafe')
        if '주차' not in context:
            continue
        if (re.search(r'자전거|이륜차|오토바이|장애인|전기차|충전구역|경차', context) or
                ('주차' not in text and re.search(r'벤치|좌석|흡연부스', compact(place)))):
            return None
        if (observation_objective(text) == 'availability' or
                re.search(r'빈주차(?:면|칸)|만차|주차(?:할수있|가능)|차(?:를)?댈(?:수|곳)', text)):
            subjects.add('parking')
    return next(iter(subjects)) if len(subjects) == 1 else None


def cafe_schema():
    properties = {key: {'type': 'string', 'enum': list(options)} for key, options in CAFE_CUES.items()}
    return {'type': 'object', 'additionalProperties': False, 'properties': properties,
            'required': list(properties)}


def consistent_conclusion(basis, answer):
    """Reject a categorical conclusion that plainly reverses the image finding."""
    text = compact(answer)
    opened = re.search(r'영업(?:중(?:이에|이네|입니다)|하고있(?:어|습))|문을열었어요', text)
    closed = re.search(r'영업(?:종료|하지않(?:아|습))|문을닫았어요|휴무예요', text)
    if basis in ('likely_open','serving_customer'):
        return not closed and (basis=='serving_customer' or not opened)
    if basis=='likely_closed':
        return not opened and not closed
    if basis in ('unclear','only_occupied_visible'):
        return not (opened or closed or re.search(r'만차(?:예|입)|빈자리(?:가)?있(?:어|습)', text))
    if basis=='visible_empty_bay':
        return not re.search(r'만차|빈자리(?:가)?없(?:어|습)',text)
    return True


PARKING_VIEWS = {
    'surface': ['unclear', 'driving_aisle', 'sidewalk_or_grass', 'marked_stall_in_parking_row'],
    'boundaries': ['unclear', 'no_two_stall_edges', 'two_edges_of_one_stall'],
    'interior': ['unclear', 'car_or_other_obstacle', 'occluded', 'unobstructed_to_back'],
}


def parking_view_result(data):
    if any(data.get(k) not in options for k,options in PARKING_VIEWS.items()):
        raise ValueError('주차면 사진의 관찰 항목을 확인하지 못했어요.')
    surface,edges,inside = (data[k] for k in PARKING_VIEWS)
    if surface=='marked_stall_in_parking_row' and edges=='two_edges_of_one_stall' and inside=='unobstructed_to_back':
        basis, summary = 'visible_empty_bay','주차면의 양옆 경계와 그 안쪽의 빈 바닥이 보여요.'
    elif surface=='marked_stall_in_parking_row' and inside=='car_or_other_obstacle':
        basis, summary = 'only_occupied_visible','확인한 주차면 안에 차량이나 장애물이 보여요.'
    else:
        basis, summary = 'unclear','사진에서 주차면의 경계와 안쪽이 비어 있는지 함께 확인하기 어려워요.'
    evidence = []
    if surface=='driving_aisle':
        evidence.append('비어 보이는 바닥이 차량 통로로 이어져요.')
    elif surface=='sidewalk_or_grass':
        evidence.append('비어 보이는 곳은 보행로나 녹지 쪽이에요.')
    elif inside=='occluded':
        evidence.append('주차면 안쪽까지 시야가 닿지 않아요.')
    elif edges=='no_two_stall_edges':
        evidence.append('한 주차면의 양쪽 경계를 함께 구분할 수 없어요.')
    return {'basis':basis,'verdict':'uncertain' if basis=='unclear' else 'observed',
            'summary':summary,'evidence':evidence,'limitations':[]}


def grounded_reason(detail, reason):
    if not detail.get('basis'):
        return True
    if detail['basis']=='unclear' and re.search(
            r'영업\s*(?:중|하)|문(?:이|을)?\s*(?:연|열려|열었|닫힌|닫았)|만차|주차\s*가능',reason):
        return False
    # Require a visible cue in a paraphrase when the classifier supplied one.
    # The model remains free to choose the sentence and the supported cue.
    cues = ' '.join(detail.get('evidence',[]))
    families = (r'조명|불빛|불이|불을|밝', r'탁자|테이블|의자|좌석|가구',
                r'셔터|차단문', r'손님|고객|사람|응대', r'카운터|화면',
                r'통로|차로|차도|주행로', r'보행|녹지|인도|보도|풀밭|잔디',
                r'경계|구획|주차선|양쪽|구분선', r'안쪽|시야|가려|가림')
    expected = [words for words in families if re.search(words,cues)]
    return not expected or any(re.search(words,reason) for words in expected)
