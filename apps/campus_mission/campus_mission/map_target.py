"""User-selected map geometry, without vehicle heading or execution authority."""
import re
from typing import Literal
from pydantic import BaseModel, ConfigDict, Field, model_validator
from shapely.geometry import Point, Polygon
from shapely.ops import unary_union


class MapTargetInput(BaseModel):
    model_config = ConfigDict(extra='forbid', allow_inf_nan=False)
    kind: Literal['point','rectangle'] = 'point'
    x: float | None = None
    y: float | None = None
    points: list[tuple[float,float]] | None = Field(default=None,min_length=4,max_length=4)
    map_fingerprint: str = Field(min_length=64,max_length=64)
    context_id: str = Field(min_length=1,max_length=100)

    @model_validator(mode='after')
    def geometry_valid(self):
        if self.kind=='point':
            if self.x is None or self.y is None or self.points is not None:
                raise ValueError('지점은 좌표 하나로 표시해 주세요.')
        else:
            if self.x is not None or self.y is not None or not self.points:
                raise ValueError('구간은 꼭짓점으로 표시해 주세요.')
            if self.kind=='rectangle' and len(self.points)!=4:
                raise ValueError('영역을 다시 드래그해서 선택해 주세요.')
            polygon=Polygon(self.points)
            if not polygon.is_valid or not polygon.exterior.is_simple or len(set(self.points))<3:
                raise ValueError('선이 서로 교차하지 않게 구간을 다시 그려 주세요.')
            edges=[(b[0]-a[0],b[1]-a[1]) for a,b in zip(self.points,self.points[1:]+self.points[:1])]
            if any(abs(a[0]*b[0]+a[1]*b[1])>1e-6*max(1.,(a[0]**2+a[1]**2)**.5*(b[0]**2+b[1]**2)**.5) for a,b in zip(edges,edges[1:]+edges[:1])):
                raise ValueError('영역을 다시 드래그해서 선택해 주세요.')
            x1,y1,x2,y2=polygon.bounds
            if polygon.area<2:
                raise ValueError('선택한 영역이 너무 작아요. 조금 더 넓게 그려 주세요.')
            if polygon.area>1000 or (x2-x1)*(y2-y1)>1600:
                raise ValueError('선택한 영역이 너무 넓어서 한 번에 살펴보기 어려워요. 조금 작게 나눠서 선택해 주세요.')
        return self

    def geometry(self):
        return {'x':self.x,'y':self.y} if self.kind=='point' else {'kind':self.kind,'points':self.points}


def scope_question(question, geometry):
    scope=('사용자가 그린 구간의 지도에서 확인된 지면만 탐색하며 미확인 공간까지 확인했다고 판단하지 않기.'
           if geometry.get('points') else '사용자가 찍은 좌표에 도착해서 보이는 범위만 확인하며 시설 전체 상태로 일반화하지 않기.')
    return question.split(' · 지도 지정 범위:',1)[0]+' · 지도 지정 범위: '+scope


def region_subject(catalog, polygon, ground, question):
    """Choose observation samples inside the drawn area, using mapped evidence only."""
    from .observation_task import shape
    from .semantic_relevance import mission_relevant
    from .semantic_vocabulary import entrance_labels, entrance_targets, named_features, requested_kind

    text = question.split(' · 지도 지정 범위:',1)[0]
    if re.search(r'전체|골고루|고르게|빠짐없이|전역',text) and not re.search(r'위주|중점|특히|집중',text):
        return ground, {'scope':'area'}
    kind = requested_kind(text)
    if re.search(r'가장자리|테두리|외곽|둘레',text) and kind in (None,'boundary','building'):
        focus, name = polygon.boundary, '선택 영역의 가장자리'
    elif re.search(r'(?:영역|구역|구간)(?:의|에서)?\s*(?:한가운데|가운데|중앙)',text):
        focus, name = polygon.centroid, '선택 영역의 중앙'
    else:
        features = [f for f in catalog.semantic.features()
                    if f.status=='verified' and f.geometry and mission_relevant(f)]
        places = list(catalog.places.values())
        entities = [*places, *features]
        named = named_features(text,entities)
        named_ids = {item.id for item in named}
        specified = entrance_targets(text,entities)
        targets = []
        for item in entities:
            registered = item.id in catalog.places
            category = item.category if registered else item.kind
            if specified is not None:
                if item not in specified:
                    continue
            elif entrance_labels(text) and kind=='entrance':
                continue
            elif kind:
                if category != kind and not (kind=='entrance' and category=='building_entrance'):
                    continue
                if named_ids and item.id not in named_ids and getattr(item,'parent_id',None) not in named_ids:
                    continue
            elif item.id not in named_ids:
                continue
            geometry = Point(item.observation_pose.x,item.observation_pose.y) if registered else shape(item)
            if geometry.intersects(polygon):
                targets.append((item.name, geometry.intersection(polygon)))
        if not targets:
            return ground, {'scope':'area'}
        focus = unary_union([geometry for _,geometry in targets])
        name = ' · '.join(dict.fromkeys(label for label,_ in targets))
    distances = [focus.distance(Point(x,y)) for x,y in ground]
    # A focused view still needs ground around the subject. Keep the sampling
    # band proportional on small selections and bounded on large selections.
    band = min(3.,max(1.,polygon.area**.5/4))
    nearest = min(distances)
    if nearest > band:
        return ground, {'scope':'area'}
    selected = [sample for sample,distance in zip(ground,distances) if distance <= nearest+band]
    return selected, {'scope':'focus','name':name}
