"""Compile bounded spatial requests against measured objects, without coordinates from an LLM."""
import math
import json
import re
from dataclasses import dataclass

import numpy as np
from shapely.geometry import Point, LineString, Polygon
from shapely.ops import nearest_points, unary_union

from .semantic_vocabulary import compact, named_features, requested_kind
from .semantic_relevance import mission_relevant


@dataclass
class ObservationTask:
    features: list
    samples: list
    tolerances: list
    relation: str
    objective: str
    max_distance: float
    min_views: int
    question: str
    frontal: bool = False
    min_distance: float = 1.5
    coverage_scope: str = 'target'

    def describe(self):
        return {'relation': self.relation, 'objective': self.objective,
                'references': [{'id': f.id, 'revision': f.revision} for f in self.features],
                'max_camera_distance_m': self.max_distance, 'minimum_views': self.min_views,
                'question': self.question, 'frontal_view':self.frontal,
                'minimum_camera_distance_m':self.min_distance,'coverage_scope':self.coverage_scope}


def shape(feature):
    g = feature.geometry
    return {'Point': lambda: Point(g.points[0]), 'LineString': lambda: LineString(g.points),
            'Polygon': lambda: Polygon(g.points)}[g.type]()


class UnverifiedTarget(ValueError):
    def __init__(self, feature):
        self.target_id, self.target_name = feature.id, feature.name
        super().__init__(f'{feature.name}: 위치·경계가 아직 검증되지 않아 정확한 관찰 포즈를 확정할 수 없습니다.')


class UnlocatedEntrance(UnverifiedTarget):
    def __init__(self, place, task, objective):
        super().__init__(place)
        self.task, self.objective = task, objective


class EntranceAreaRequired(UnlocatedEntrance):
    def __init__(self, place, task, objective):
        super().__init__(place, task, objective)
        self.notice = f'{place.name}에서 여러 지점을 살펴볼 관찰 범위를 지도에 영역으로 표시해 주세요.'
        self.args = (self.notice,)


class AmbiguousTarget(ValueError):
    def __init__(self,features):
        self.candidate_ids=[f.id for f in features]
        super().__init__('해당 시설이 여러 개입니다: '+', '.join(f.name for f in features[:6]))


def checked(feature):
    if not mission_relevant(feature):
        raise ValueError('임무에 사용할 의미 대상으로 등록되지 않은 항목입니다.')
    if feature.status != 'verified' or feature.geometry is None:
        raise UnverifiedTarget(feature)
    return feature


def compile_task(planner, target, question='', view_adjustment=''):
    """Supported relations are explicit and bounded; unsupported direction is never dropped."""
    all_features = [f for f in planner.store.features() if mission_relevant(f)]
    geometry_question = question
    if target.kind == 'parking':
        # “The lot between A and B” identifies a lot. Only the words outside
        # that grounded name describe which part of it the rover should inspect.
        from .dialogue_grounding import facility_description
        description = facility_description(question, all_features)
        if description and description[0].id == target.id:
            geometry_question = description[1]
    references = named_features(geometry_question, all_features)
    text = compact(geometry_question)
    # A literal facility name may itself contain '사이', '앞', or a category
    # different from its precise subfeature. Parse only the remaining request.
    names=sorted({compact(a) for f in references for a in [f.name,*f.aliases] if a},key=len,reverse=True)
    for name in names:
        text=text.replace(name,'')
    # The resolved task/object and a later view correction are separate inputs.
    # Facility nouns in a correction must not restart child-object lookup.
    view_text=compact(view_adjustment) if view_adjustment else text
    frontal=bool(re.search(r'중앙|가운데|정면|똑바로',view_text) and re.search(r'바라|확인|촬영|찍|보이|화면|봐|방향',view_text))
    qualifier_text=text+(' '+view_text.replace('정면','') if frontal else ' '+view_text)
    if view_adjustment and not re.search(r'중앙|가운데|정면|똑바로|가까이|가깝게|멀리|떨어져|자세히',view_text):
        raise ValueError('방향을 어떻게 바꿀지 조금 더 알려주세요. 대상 정면을 볼지, 더 가까이에서 볼지 정해 주시면 다시 계획할게요.')
    if frontal:text=text.replace('정면','')
    if re.search(r'좌측|우측|왼쪽|오른쪽|뒤쪽|뒷쪽|뒤편|뒷편|건물뒤|앞쪽|앞편|정면|후면|맞은편|건너편|첫번째|마지막', qualifier_text.replace('정면','') if frontal else qualifier_text):
        raise ValueError('바라보는 기준이 필요합니다. 동서남북 방향이나 연결된 장소를 지정해 주세요.')
    if re.search(r'그늘|햇빛|가장한산|모든곳|캠퍼스전체|지도전체', text):
        raise ValueError('현재는 그 조건의 위치나 전체 범위를 확정할 수 없습니다. 특정 시설이나 구간을 지정해 주세요.')
    between = '사이' in text
    around = bool(re.search(r'주변|둘레|근처|인근', text))
    edge = bool(re.search(r'경계|외곽|따라|둘레', text))
    direction = next((d for d in ('북','남','동','서') if re.search(d+r'(?:쪽|측|편)', text)), None)
    axis=None
    if direction:
        with planner.store.connect() as db:
            row=db.execute("SELECT value FROM metadata WHERE key='geographic_north'").fetchone()
        north=json.loads(row[0]) if row else {}
        if not (north.get('verified') and north.get('map_fingerprint')==planner.catalog.fingerprint
                and isinstance(north.get('yaw'),(float,int)) and math.isfinite(north['yaw'])
                and north.get('source')):
            raise ValueError('이 지도의 실제 동서남북 정합이 검증되지 않았습니다. 연결된 장소나 시설 이름으로 지정해 주세요.')
        angle=north['yaw']+{'북':0,'서':math.pi/2,'남':math.pi,'동':-math.pi/2}[direction]
        axis=(math.cos(angle),math.sin(angle))
    relation = 'between' if between else 'surroundings' if around else 'boundary' if edge else 'directional' if direction else 'target'
    from .dialogue_grounding import observation_objective
    objective = observation_objective(text)
    radius = 3.
    numeric = re.search(r'(\d+(?:\.\d+)?)\s*(?:m|미터)', question+' '+view_adjustment, re.I)
    if numeric:
        if not around or not re.search(r'반경|주변|이내', text):
            raise ValueError('거리 지정은 현재 주변 반경에만 적용됩니다. 예: 건물 주변 반경 3m.')
        radius = float(numeric[1])
        if not 1 <= radius <= 8:
            raise ValueError('주변 관찰 반경은 1~8m로 나누어 요청해 주세요.')
    desired = requested_kind(text)
    if (relation=='target' and target.kind=='entrance' and
            any(f.id==target.parent_id and f.kind==desired for f in references)):
        # A cafe/building may be approached via its verified entrance. Its
        # named parent and category identify that facility, not a new child of
        # the door (e.g. “the closest cafe, selected Paradise Cafe”).
        desired=target.kind
    explicit_child=references[0] if len(references)==1 and references[0].parent_id==target.id else None
    if explicit_child:desired=explicit_child.kind
    if desired=='boundary' and '울타리' not in text: desired=None
    if re.search(r'영업|문이|문을', text): desired = 'entrance'
    selected = [target]
    if between:
        if len(references) != 2 or target.id not in {f.id for f in references}:
            raise ValueError('사이 구간은 지도에서 식별되는 두 장소 이름이 필요합니다.')
        selected = [checked(f) for f in references]
    elif desired and desired != target.kind:
        # Resolve children first; nearby metric objects are eligible only when requested.
        candidates = [f for f in all_features if f.kind == desired and f.parent_id == target.id]
        if explicit_child:candidates=[f for f in candidates if f.id==explicit_child.id]
        if around and target.status == 'verified' and target.geometry:
            candidates += [f for f in all_features if f.kind == desired and f not in candidates and
                           f.status == 'verified' and f.geometry and shape(target).distance(shape(f)) <= radius]
        if direction:
            checked(target)
            c = shape(target).centroid
            candidates = [f for f in candidates if f.geometry and
                          (shape(f).centroid.x-c.x)*axis[0]+(shape(f).centroid.y-c.y)*axis[1] > 0]
        if not candidates:
            raise ValueError('요청한 하위 시설의 위치 근거가 없습니다. 영상 발견 후보의 위치 검증이 필요합니다.')
        if len(candidates) > 1 and not re.search(r'모두|전체|각각|여러|주변|둘레', text):
            raise AmbiguousTarget(candidates)
        selected = candidates
        relation = 'objects'
    elif len(references) > 1:
        raise ValueError('여러 장소를 한꺼번에 지정했습니다. 두 장소 사이 구간 또는 한 장소의 주변으로 요청해 주세요.')
    coverage_scope='target'
    # A visually identified group can have measured fronts without a surveyed
    # footprint. Use only those children and retain the partial-observation scope.
    # Never extend this to arbitrary buildings or invent their whole boundary.
    if selected==[target] and target.kind in ('bench','seating') and relation=='target' and desired in (None,target.kind):
        fronts=[f for f in all_features if f.parent_id==target.id and f.kind==target.kind
                and f.status=='verified' and f.geometry_scope=='observed_surface']
        if fronts and target.status!='verified':
            selected=fronts;relation='objects'
    if selected==[target] and target.kind=='parking' and relation=='target' and desired in (None,'parking'):
        sections=[f for f in all_features if f.parent_id==target.id and f.kind=='parking_section' and f.status=='verified']
        if sections and target.status!='verified':
            if re.search(r'전체|모든|몇\s*대|총|전부',text):
                raise ValueError('주차장 전체 주차면은 아직 측정되지 않았어요. 확인된 주차열 구간의 빈자리부터 살펴볼까요?')
            selected=sections;relation='parking_sections';coverage_scope='verified_sections_only'
    selected = [checked(f) for f in selected]
    if any(f.kind=='parking_section' for f in selected):coverage_scope='verified_sections_only'
    if any(f.geometry_scope=='observed_surface' for f in selected):
        if relation in ('boundary','directional','between','surroundings') or re.search(r'전체|전부|총|모든',text):
            raise ValueError('이 시설은 보이는 한쪽 면의 위치만 확인돼 있어요. 우선 그쪽에서 살펴볼까요?')
        coverage_scope='observed_surface_only'
    if len(selected) > 12:
        raise ValueError('대상이 너무 많습니다. 구역을 나누어 주세요.')
    samples, tolerances = [], []
    if relation == 'between':
        a, b = map(shape, selected)
        p, q = nearest_points(a, b)
        if p.distance(q) < 1 or p.distance(q) > 30:
            raise ValueError('두 장소 사이에 1~30m 범위의 분리된 관찰 구간이 필요합니다.')
        # For footprints, inspect the full intervening area. A single nearest
        # corner-to-corner cross-section misses most of a long shared corridor.
        objects=unary_union([a,b])
        region=objects.convex_hull.difference(objects)
        if region.area < .01:
            region=LineString([p,q]).buffer(1.5,cap_style=2).difference(objects)
    elif relation == 'surroundings':
        a = shape(selected[0])
        region = a.buffer(radius).difference(a.buffer(.5))
    else:
        region = None
    if region is not None:
        x1,y1,x2,y2 = region.bounds
        if (x2-x1)*(y2-y1) > 1200:
            raise ValueError('관찰 구역이 너무 넓습니다. 구간을 나누어 주세요.')
        for x in np.arange(x1+.5,x2,1.):
            for y in np.arange(y1+.5,y2,1.):
                # Observe accessible ground; do not infer a traversable corridor from a name.
                if region.contains(Point(x,y)) and planner.free(x,y):
                    samples.append((float(x),float(y)));tolerances.append(0.)
    else:
        from .semantic import Geometry
        for f in selected:
            g=f.geometry
            if g.type=='Polygon' and (edge or direction or f.kind in ('building','cafe')):
                g=Geometry(type='LineString',points=g.points)
            points=planner.samples(g)
            if direction and relation != 'objects':
                c=shape(f).centroid
                points=[p for p in points if (p[0]-c.x)*axis[0]+(p[1]-c.y)*axis[1] > .01]
            samples.extend(points)
            tolerances.extend([f.uncertainty_m if f.geometry_scope=='observed_surface' or f.kind in ('entrance','boundary','building','cafe','sign') else 0.] * len(points))
    if not samples:
        raise ValueError('요청한 범위에 관찰할 수 있는 지도 표본이 없습니다.')
    if len(samples)>300:
        raise ValueError('관찰 범위가 너무 넓습니다. 300개 이하 표본의 작은 구간으로 나누어 주세요.')
    vending_detail=any(f.kind=='vending_machine' for f in selected) and bool(re.search(r'가격|상품|음료|판매|작동|고장|품절|재고',text))
    max_distance=4. if objective=='read_text' or vending_detail or any(f.kind in ('sign','notice_board') for f in selected) else 8.
    if re.search(r'가까이|가깝게|자세히', view_text):max_distance=4.
    min_distance=5. if re.search(r'멀리|떨어져',view_text) else 1.5
    if coverage_scope=='observed_surface_only' and any(f.kind in ('smoking_area','entrance') for f in selected):
        min_distance=max(min_distance,5.)
    min_views=2 if relation in ('between','surroundings','parking_sections') or any(f.kind in ('parking','parking_section') for f in selected) else 1
    return ObservationTask(selected,samples,tolerances,relation,objective,max_distance,min_views,question,frontal,min_distance,coverage_scope)
