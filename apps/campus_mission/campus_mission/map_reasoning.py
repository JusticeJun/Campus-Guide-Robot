"""Map-grounded destination suggestions, awaiting user confirmation and routing.

Building artwork is a spatial prior, never surveyed entrance geometry. Candidate
XY comes from current known-free occupancy; the LLM selects among these points.
"""
import hashlib
import json
import math
import re
import uuid

from shapely.geometry import LineString, Point, Polygon
from shapely.ops import nearest_points, unary_union

from .catalog import Pose
from .dialogue_grounding import physical_task, unsupported_action
from .observation_task import AmbiguousTarget, UnlocatedEntrance, compile_task
from .semantic import ObservationPlanner
from .semantic_vocabulary import KINDS, compact, destination_reference, entrance_labels, entrance_targets, named_features, requested_kind


def candidate_id(option, fingerprint):
    fields = [fingerprint, option['anchor_id'], option['position'], option['view_point'], option['anchor_digest']]
    return 'proposal_'+hashlib.sha256(json.dumps(fields, sort_keys=True).encode()).hexdigest()[:20]


def _anchors(catalog, text):
    features = [f for f in catalog.semantic.features()
                if f.status != 'rejected' and f.kind in ('building', 'cafe', 'landmark') and f.geometry]
    matches = named_features(text, features)
    result = []
    for feature in matches:
        geometry = feature.geometry
        shape = Polygon(geometry.points) if geometry.type == 'Polygon' else Point(geometry.points[0])
        result.append({'id': feature.id, 'name': feature.name, 'shape': shape,
                       'source': 'measured_geometry' if feature.status == 'verified' else 'approximate_map_annotation',
                       'digest': hashlib.sha256(feature.model_dump_json().encode()).hexdigest()})
    if len(result) >= 2:
        return result[:2]
    # Use only artwork already checked against this occupancy map fingerprint.
    display = catalog.display
    for label in display.get('labels', []):
        if label.get('kind') not in ('building', 'cafe') or compact(label['name']) not in compact(text):
            continue
        if any(compact(a['name']) == compact(label['name']) for a in result):
            continue
        point = Point(label['x'], label['y'])
        regions = [Polygon(r['points']) for r in display.get('regions', [])
                   if r['kind'] in ('building', 'context_building') and Polygon(r['points']).covers(point)]
        if len(regions) != 1:
            continue
        result.append({'id': 'label_'+label['name'], 'name': label['name'], 'shape': regions[0],
                       'source': 'approximate_map_annotation', 'digest': display['revision']})
    return result[:2]


def intent_priors(manager, text, history=None):
    """Expose relevant map labels as spatial priors, without registering poses."""
    from types import SimpleNamespace
    anchors = _anchors(manager.catalog, text)
    if len(anchors) < 2 and history:
        earlier = ' '.join(item['content'] for item in history[-6:])
        current_ids = {a['id'] for a in anchors}
        anchors.extend(a for a in _anchors(manager.catalog, earlier) if a['id'] not in current_ids)
    return [SimpleNamespace(id=a['id'], name=a['name'], aliases=[], category='building',
                            parent_id='', tasks=['navigate', 'photograph', 'inspect'],
                            note='지도에 표시된 건물. 출입구와 도착 좌표는 미확정이며 주변 길에서 후보를 골라 확인해야 함')
            for a in anchors[:2]]


def _approach_evidence(catalog, anchor):
    # The display geometry may guide ranking, but only measured occupancy decides
    # if the vehicle fits. A nearby door must belong to this building.
    surfaces = []
    for region in catalog.display.get('regions', []):
        if region['kind'] in ('walkway', 'plaza', 'gray_plaza'):
            polygon = Polygon(region['points'])
            if polygon.distance(anchor['shape']) <= 15.:
                surfaces.append((region['kind'], polygon))
    doors = []
    for feature in catalog.semantic.features():
        if (feature.kind != 'entrance' or feature.status != 'verified' or not feature.geometry or
                (feature.parent_id != anchor['id'] and anchor['id'] not in feature.connects_to)):
            continue
        geom = feature.geometry
        doors.append(Point(geom.points[0]) if geom.type == 'Point' else
                     LineString(geom.points) if geom.type == 'LineString' else Polygon(geom.points))
    return surfaces, unary_union(doors) if doors else None


def _registered_entrance(place):
    if place.category in ('entrance','building_entrance'):
        return True
    door = '(?:'+'|'.join(KINDS['entrance'])+')(?:앞|쪽)?'
    return (any(re.search(door+'$', compact(name)) for name in (place.name,*place.aliases)) or
            (place.source == 'operator' and re.fullmatch(door, compact(place.note)) is not None))


def build_context(manager, text, history=None, decision=None):
    if decision and decision.get('nearest'):
        return None  # The category comparison in preview_plan must see all facilities.
    # The model decides whether the user requested a physical action. The old
    # text gate is kept only for standalone/legacy callers without a decision.
    task = decision.get('task') if decision is not None else physical_task(text)
    if task not in ('navigate', 'photograph', 'inspect'):
        return None
    if decision is None and (unsupported_action(text) or re.search(
            r'가지\s*마|하지\s*마|찍지\s*마|하지\s*말|가지\s*말|만약|라면|한다면|가면\s*안|갈\s*수\s*있', text)):
        return None
    utterance = text
    if decision is not None:
        text = decision.get('question') or text
    # A short model objective may retain the building but omit the user's
    # more specific entrance. Check the original reference in that case.
    reference = text
    target_kind = requested_kind(text)
    if requested_kind(utterance)=='entrance' and (target_kind in (None,'building','cafe') or
            (target_kind=='entrance' and entrance_labels(utterance) and not entrance_labels(text))):
        reference = utterance
    places = manager.intent_places(reference, history)
    if decision is not None:
        reference = destination_reference(reference, places, decision.get('place_id'))
        text = destination_reference(text, places, decision.get('place_id'))
    qualified = entrance_targets(reference, places)
    if qualified:
        ids = {p.id for p in qualified}
        if ids.intersection(manager.catalog.places) or any(
                f.id in ids and f.status=='verified' and f.geometry for f in manager.catalog.semantic.features()):
            return None  # An explicitly located entrance keeps its own pose.
    if decision is not None and task in ('inspect','photograph') and qualified is None:
        # A building outline can be approximate while its exterior door or
        # sign is independently surveyed. Use the observation requested of
        # that facility before inferring an unrelated free point near its wall.
        feature=next((f for f in manager.catalog.semantic.features() if f.id==decision.get('place_id')),None)
        if feature is not None and feature.kind in ('building','cafe','entrance','sign','notice_board'):
            try:
                compile_task(ObservationPlanner(manager.catalog),feature,text,decision.get('view_adjustment',''))
            except AmbiguousTarget:
                raise
            except ValueError:
                pass  # No grounded view for this request; try the map evidence below.
            else:
                return None
    named_places = named_features(reference, list(manager.catalog.places.values()))
    if qualified is None and named_places and (requested_kind(reference)!='entrance' or
                                               any(_registered_entrance(p) for p in named_places)):
        return None  # Simple saved destinations need no extra reasoning call.
    # If the accepted action names an entrance, a generic building waypoint
    # cannot become that entrance when inference has no usable geometry.
    unresolved_parent = None
    if decision is not None and requested_kind(reference)=='entrance':
        unresolved_parent = manager.catalog.places.get(decision.get('place_id'))
        if unresolved_parent is None and len(named_places)==1:
            unresolved_parent = named_places[0]
    anchors = _anchors(manager.catalog, text)
    if not anchors and decision is not None:
        prior = next((p for p in intent_priors(manager, utterance, history)
                      if p.id == decision.get('place_id')), None)
        if prior:
            anchors = _anchors(manager.catalog, prior.name)
    if not anchors and unresolved_parent is None:
        return None
    # A named facility (parking, bench, etc.) must not become a nearby building
    # merely because its parent is known. Its own spatial evidence is required.
    if requested_kind(text) not in (None, 'building', 'cafe', 'entrance'):
        return None
    from .plan_preview import planning_signature, planning_start
    start, _, _ = planning_start(manager)
    planner = ObservationPlanner(manager.catalog)
    options = []
    anchor_data = []
    qualifier = next(iter(re.findall(r'정문|후문|옆문|측문|출입구|출입문|입구', reference)), '')
    for anchor in anchors:
        shape = anchor['shape']
        surfaces, linked_entrances = _approach_evidence(manager.catalog, anchor)
        center = shape.representative_point()
        samples = []
        for offset in (3., 5., 8., 12.):
            ring = shape.buffer(offset).exterior
            for i in range(64):
                p = ring.interpolate(i/64, normalized=True)
                if shape.covers(p) or not planner.free(p.x, p.y):
                    continue
                wall = nearest_points(p, shape)[1]
                distance = p.distance(wall)
                view = None
                for radius in (2., 3., 4., 5.):
                    if radius >= distance-.3:
                        continue
                    aim = (p.x+(wall.x-p.x)*radius/distance, p.y+(wall.y-p.y)*radius/distance)
                    if planner.visible((p.x, p.y), aim):
                        view = {'x': aim[0], 'y': aim[1]}
                        break
                if task != 'navigate' and not view:
                    continue
                u, v = manager.catalog.world_to_pixel(Pose(x=p.x, y=p.y, yaw=0))
                clearance = float(planner.clearance[int(round(v)), int(round(u))])
                score = min(clearance, 3.)-abs(distance-5.)*.15
                access = {}
                if surfaces:
                    surface_distance, surface = min((polygon.distance(p), kind) for kind, polygon in surfaces)
                    access['mapped_pedestrian_surface'] = 'plaza' if surface == 'gray_plaza' else surface
                    access['distance_to_mapped_pedestrian_surface_m'] = round(surface_distance, 2)
                    score -= .25 * min(surface_distance, 12.)
                if linked_entrances is not None:
                    entrance_distance = linked_entrances.distance(p)
                    access['distance_to_verified_linked_entrance_m'] = round(entrance_distance, 2)
                    score -= .5 * min(entrance_distance, 20.)
                if start:
                    score -= math.hypot(p.x-start['x'], p.y-start['y'])*.005
                samples.append((score, p, view or {'x': wall.x, 'y': wall.y}, clearance, access))
        selected = []
        for score, point, view, clearance, access in sorted(samples, key=lambda item: item[0], reverse=True):
            if any(point.distance(previous) < 6. for previous in selected):
                continue
            selected.append(point)
            option = {'anchor_id': anchor['id'], 'anchor_digest': anchor['digest'],
                      'name': anchor['name']+(' '+qualifier if qualifier else '')+' 접근 후보',
                      'position': {'x': point.x, 'y': point.y}, 'view_point': view,
                      'approximate': True, 'source': 'map_inference', 'entrance_verified': False,
                      'location_note': '건물 주변의 확인된 길 · 출입구 세부 위치는 추정',
                      'clearance_m': round(clearance, 2), 'anchor_source': anchor['source'],
                      'access_context': access}
            option['id'] = candidate_id(option, manager.catalog.fingerprint)
            options.append(option)
            if len(selected) == 4:
                break
        anchor_data.append({'id': anchor['id'], 'name': anchor['name'], 'source': anchor['source'],
                            'bounds': list(shape.bounds), 'center': [center.x, center.y]})
    if not options:
        if unresolved_parent is not None:
            raise UnlocatedEntrance(unresolved_parent, task, reference)
        return None
    return {'id': uuid.uuid4().hex, 'map_fingerprint': manager.catalog.fingerprint,
            'signature': planning_signature(manager.catalog), 'display_revision': manager.catalog.display.get('revision'),
            'request': text, 'task': task, 'anchors': anchor_data, 'options': options[:8]}


async def propose(manager, ai, text, history=None, decision=None):
    import asyncio
    from .entrance_area import area_requested
    if decision and decision.get('place_id') == 'described_map_location':
        return None
    if decision is not None and area_requested(decision,text):
        return None  # An area gets a multi-stop preview, not one approach pin.
    if not hasattr(ai, 'choose_map_candidates'):
        return None
    context = await asyncio.to_thread(build_context, manager, text, history, decision)
    if not context:
        return None
    ai.progress('locating', '지도에 있는 건물과 주변 길을 보고 접근 지점을 고르고 있습니다.')
    choice = await ai.choose_map_candidates(text, context)
    ids = choice['candidate_ids']
    allowed = {option['id']: option for option in context['options']}
    if not 1 <= len(ids) <= 2 or len(set(ids)) != len(ids) or any(value not in allowed for value in ids):
        raise ValueError('현재 지도에 표시할 수 있는 후보를 선택하지 못했습니다.')
    context['options'] = [{**allowed[value], 'number': index+1} for index, value in enumerate(ids)]
    context['reply'] = choice['reply']
    context['inferred'] = True
    return context


def confirmed_candidate(manager, pending, selected):
    catalog = manager.catalog
    if pending.get('display_revision') != catalog.display.get('revision'):
        raise ValueError('지도 표시 정보가 바뀌었어요. 목적지 후보를 다시 확인해 주세요.')
    if selected['id'] != candidate_id(selected, catalog.fingerprint):
        raise ValueError('목적지 후보 좌표가 바뀌었어요. 새 후보를 확인해 주세요.')
    point, view = selected['position'], selected['view_point']
    planner = ObservationPlanner(catalog)
    if not planner.free(point['x'], point['y']):
        raise ValueError('이 후보에 설 공간을 확인하지 못했어요. 다른 접근 지점을 확인해 주세요.')
    return {'task': pending['task'], 'place_id': 'map_target', 'category': '', 'nearest': False,
            'question': pending['request'], 'map_target': dict(point),
            'heading_reference': {'samples': [[view['x'], view['y']]], 'references': []},
            'inferred_destination': {'name': selected['name'], 'anchor_id': selected['anchor_id'],
                                     'source': selected['anchor_source'], 'entrance_verified': False},
            'reply': pending.get('reply', '')}
