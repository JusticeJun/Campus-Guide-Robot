"""Propose separated camera views around a grounded outdoor map reference."""
import math
import re
from types import SimpleNamespace

import numpy as np
from shapely.affinity import rotate
from shapely.geometry import Point, box

from .observation_task import EntranceAreaRequired, ObservationTask, UnlocatedEntrance, shape
from .photo_policy import PhotoQuantityError
from .semantic import Geometry, ObservationPlanner
from .semantic_vocabulary import compact, destination_reference, entrance_area_requested, entrance_labels, entrance_targets, requested_kind


def area_requested(request, utterance):
    return (request.get('task') in ('photograph','inspect') and not request.get('map_target')
            and entrance_area_requested(utterance)
            and requested_kind(utterance) in (None,'entrance','building','cafe'))


def _bounds(source, geometry):
    text=compact(source)
    # A geographic side requires a surveyed frame. A single center cannot
    # resolve an unmeasured direction, multiple facilities, or a campus-wide sweep.
    if re.search(r'캠퍼스전체|학교전체|(?:동|서|남|북|왼|오른)쪽|실내|내부|건너편|맞은편|사이',text):
        raise ValueError('참조 경계가 필요합니다.')
    radius=re.search(r'반경(?:약)?(\d+(?:\.\d+)?)(미터|m(?!m))|'
                     r'(\d+(?:\.\d+)?)(미터|m(?!m))(?:반경|이내|범위)',text)
    if not radius and re.search(r'반경|\d(?:km|cm|mm|킬로미터|센티미터)|\d+(?:\.\d+)?(?:m|미터)',text):
        raise ValueError('요청한 거리의 기준을 확인해야 합니다.')
    distance=float(radius.group(1) or radius.group(3)) if radius else 5.
    if not 1.5<=distance<=math.sqrt(20000/math.pi):
        raise ValueError('한 번에 검토할 수 있는 범위를 벗어납니다.')
    region=geometry.buffer(distance)
    if geometry.geom_type=='Polygon':
        region=region.difference(geometry.buffer(.76))
    if region.area>20000:
        raise ValueError('한 번에 검토할 수 있는 범위를 벗어납니다.')
    return region,distance, bool(radius)


def _reference(manager, request, utterance):
    from .map_reasoning import _anchors, build_context
    catalog=manager.catalog
    target=request.get('place_id','')
    named=[*catalog.places.values(),*catalog.semantic.targets()]
    text=destination_reference(utterance,named,target)
    query=request.get('question') or text
    reference=text if requested_kind(text)=='entrance' else query
    saved=catalog.places.get(target)
    features=catalog.semantic.features()
    if requested_kind(reference)!='entrance' and any(f.status=='verified' and f.geometry and
            (f.id==target or (saved and compact(saved.name)==compact(f.name))) for f in features):
        # Measured facilities already compile geographic directions, perimeters
        # and child features against their surveyed geometry and map frame.
        return None
    exact=entrance_targets(reference,named)
    stored=[p for p in (exact or []) if p.id in catalog.places]
    mapped=_anchors(catalog,text) or _anchors(catalog,query)
    doors={p.id for p in exact or []}
    measured=[f for f in features if f.id in doors and f.status=='verified' and f.geometry]
    if measured and len(measured)==1 and not stored:
        f=measured[0]
        return f,shape(f),'verified_entrance',mapped
    if len(stored)==1:
        saved=stored[0]
        pose=saved.observation_pose
        return saved,Point(pose.x,pose.y),'registered_entrance',mapped
    if requested_kind(reference)=='entrance':
        try:
            context=build_context(manager,text,decision=request)
        except UnlocatedEntrance as error:
            raise EntranceAreaRequired(SimpleNamespace(id=error.target_id,name=error.target_name),request['task'],text) from error
        if context and len(context['anchors'])==1:
            option=context['options'][0]
            anchor=SimpleNamespace(id=option['anchor_id'],name=option['name'])
            return anchor,Point(option['position']['x'],option['position']['y']),'estimated_entrance_approach',mapped
        unknown=saved or SimpleNamespace(id=target,name=mapped[0]['name'] if len(mapped)==1 else '요청한 출입구')
        raise EntranceAreaRequired(unknown,request['task'],text)
    if len(mapped)==1:
        item=mapped[0]
        return SimpleNamespace(id=item['id'],name=item['name']),item['shape'],item['source'],mapped
    if saved:
        pose=saved.observation_pose
        return saved,Point(pose.x,pose.y),'registered_place',mapped
    return None


def automatic_area_plan(manager, request, start):
    source=request.get('source_text') or request.get('question','')
    if not area_requested(request,source):
        return None
    ref=_reference(manager,request,source)
    if not ref:
        return None
    place,geometry,anchor_source,building_shapes=ref
    if place.id in manager.catalog.places and request['task'] not in manager.catalog.places[place.id].tasks:
        raise ValueError('해당 요청을 지원하는 등록 목적지가 없습니다.')
    try:
        region,radius,explicit_radius=_bounds(source,geometry)
        for building in building_shapes:
            if building['shape'].geom_type=='Polygon':
                region=region.difference(building['shape'].buffer(.76))
        # Clip candidate work to the occupancy map while retaining the original
        # coverage boundary for reporting. Unknown ground is never an observation.
        c=manager.catalog
        x0,y0=c.origin[:2]
        extent=rotate(box(x0,y0,x0+c.width*c.resolution,y0+c.height*c.resolution),
                      c.origin[2],origin=(x0,y0),use_radians=True)
        clipped=region.intersection(extent)
        if clipped.is_empty or clipped.area<3:
            raise ValueError('확인된 지면이 부족합니다.')
        x1,y1,x2,y2=clipped.bounds
        spacing=max(1., math.sqrt((x2-x1)*(y2-y1)/64.))
        planner=ObservationPlanner(c)
        positions=[];possible=0
        for x in np.arange(x1+spacing/2,x2,spacing):
            for y in np.arange(y1+spacing/2,y2,spacing):
                if clipped.covers(Point(x,y)):
                    possible+=1
                    if planner.free(x,y):
                        positions.append((float(x),float(y)))
        if len(positions)<2:
            raise ValueError('서로 떨어진 두 관찰점이 필요합니다.')
        # Spatial samples and camera base positions are both inside the user’s
        # requested region. The optical model and occupancy select the headings.
        center=geometry.representative_point()
        f=SimpleNamespace(id=place.id,name=place.name,kind='landmark',revision=0,uncertainty_m=.5,
                          geometry=Geometry(type='Point',points=[(center.x,center.y)]),evidence=[])
        task=ObservationTask([f],positions,[0.]*len(positions),'suggested_area','inspect',8.,2,
                             request.get('question') or source,coverage_scope='mapped_visible_area_only')
        quantity=request.get('photo_quantity') or {}
        total=quantity.get('count') if quantity.get('scope')=='total' else quantity.get('total')
        if total and total<2:
            raise PhotoQuantityError('이 범위에는 두 곳 이상에서 촬영해야 해요. 전체 수량을 늘리거나 한 지점만 선택해 주세요.')
        per_stop=quantity.get('count',1) if quantity.get('scope')=='per_stop' else 1
        max_views=total//per_stop if total else 16
        if max_views<2:
            raise PhotoQuantityError('전체 사진 수량과 지점당 수량으로는 두 곳 이상을 살펴볼 수 없어요.')
        result=planner._plan_task(f,task,start,allow_partial=True,candidate_positions=positions,
                                  min_stop_separation=2.,max_views=max_views)
    except PhotoQuantityError:
        raise
    except ValueError as error:
        raise EntranceAreaRequired(place,request['task'],source) from error
    name=place.name
    labels=entrance_labels(source)
    if len(labels)==1 and not entrance_labels(name):
        name+=' '+next(iter(labels))
    result.update(source='suggested_observation_area',target_name=name+' 주변 관찰 후보',display_revision=c.display.get('revision'),
                  target_id=place.id if re.fullmatch(r'[a-z][a-z0-9_]{0,63}',place.id) else 'map_target')
    result['observation_task'].update(anchor_source=anchor_source, search_distance_m=radius,
                                    anchor_position={'x':center.x,'y':center.y},
                                    distance_specified=explicit_radius, map_sample_count=possible,
                                    known_ground_samples=len(positions),observed_after_capture=False)
    result['limitations'].append('지도에서 설 수 있고 시야가 닿는 지점들의 제안입니다. 촬영 전에는 현장 상황을 알 수 없으며, 전체 구역에 대한 관찰을 보장하지 않습니다.')
    return result
