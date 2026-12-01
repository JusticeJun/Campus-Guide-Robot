"""Validate model-selected arguments; historical interpretation lives in tests."""
import re


def validate_facility_reference(decision, prompt, facilities, state, runtime, places):
    """Check a model decision against the facilities identified on the current map."""
    from .reply_evidence import reply_issue
    ids = [p.id for p in facilities]
    physical = decision['task'] in ('inspect', 'photograph', 'navigate')
    pending = state.get('pending_plan')
    if physical:
        if len(ids) > 1 and pending and pending.get('place_id') == decision['place_id']:
            return decision  # The current conversation already identifies this facility.
        if len(facilities) == 1 and decision['task'] in ('photograph', 'inspect') and not decision['nearest']:
            from .catalog import Place
            from .semantic_vocabulary import compact
            selected = next((p for p in places if p.id == decision['place_id']), None)
            facility = facilities[0]
            # observation_plan resolves a saved waypoint to its namesake semantic
            # feature and checks its geometry. Keep the operator's selected ID for review.
            if (isinstance(selected, Place) and not isinstance(facility, Place)
                    and compact(selected.name) == compact(facility.name) and compact(facility.name) in compact(prompt)):
                return decision
        if decision['nearest'] or ids != [decision['place_id']]:
            raise ValueError('시설 하나를 특정할 지도 근거가 없습니다. 원문과 시설 후보를 다시 대조하세요. '
                             '후보가 여러 곳이고 지정 단서가 없으면 원래 작업을 보존해 어느 시설인지 물어보세요.')
        # A model summary can add an unrequested entrance, causing the spatial
        # planner to replace the lot with that entrance. An independent request
        # already contains the complete objective in the operator's own words.
        if not pending and not state.get('pending_choices'):
            return {**decision, 'question':prompt}
    if decision['task'] == 'clarify' and len(ids) > 1:
        reply = decision['reply']
        def normalized(label):
            return re.sub(r'[\W_]+', '', label.casefold())
        if (not decision.get('requested_task') or not all(normalized(p.name) in normalized(reply) for p in facilities)
                or not re.search(r'어느|어디|어떤|몇\s*번|고르|골라|선택|아니면|인가요.*인가요|일까요.*일까요', reply)
                or reply_issue(reply, 'clarify', runtime)):
            raise ValueError('방문할 시설을 묻는 답에는 원래 작업과 모든 후보의 지도 이름이 필요합니다. '
                             'reply에는 후보를 빠짐없이 소개하고 어디를 원하는지 물어보세요.')
        return {**decision, '_candidate_ids':ids}
    return decision


def validate_model_intent(data, prompt, places):
    """Validate model arguments without reinterpreting Korean or writing a reply.

    Geometry, route and approval checks remain in the mission planner. The
    archived rule-router below is retained for old diagnostic fixtures only.
    """
    physical = data['task'] in ('navigate', 'photograph', 'inspect')
    if data['task'] == 'select_candidate':
        if type(data.get('selection')) is not int or not 1 <= data['selection'] <= 8:
            raise ValueError('select_candidate requires one displayed candidate number')
    elif 'selection' in data:
        data = {k: v for k, v in data.items() if k != 'selection'}
    if data['task'] in ('correct_origin','revise_plan') and (data['place_id'] or data['question'].strip()):
        raise ValueError('위치 정정과 단순 수정 대기에는 목적지나 작업 인자를 지정할 수 없습니다.')
    if not physical:
        return {**data, 'place_id': '', 'category': '', 'nearest': False,
                'question': data['question'] if data['task'] in ('search', 'locate') else ''}
    if data['nearest']:
        if data['category'] not in {p.category for p in places}:
            raise ValueError('requested nearest facility category has no map candidates')
        return {**data, 'place_id': '', 'question': data['question'] or prompt}
    selected = next((p for p in places if p.id == data['place_id']),None)
    if selected is None:
        raise ValueError('physical action requires a valid target; unresolved target needs clarify')
    if getattr(selected,'category','') == 'map_area':
        return {**data, 'category':'', 'nearest':False, 'question':prompt if not data['question'] else prompt+' · '+data['question']}
    if data['task'] == 'navigate' and getattr(selected, 'category', '') == 'building':
        from .catalog import Place
        from .semantic_vocabulary import compact, entrance_targets
        # A building outline and its saved arrival waypoint may share a name.
        # Bind an approach to the saved pose only for the same destination.
        doors = entrance_targets(prompt, places)
        waypoints = [p for p in places if isinstance(p, Place) and 'navigate' in p.tasks
                     and compact(p.name) == compact(selected.name) and (doors is None or p in doors)]
        if len(waypoints) == 1:
            selected = waypoints[0]
            data = {**data, 'place_id': selected.id}
    # If both the operator and the generated answer explicitly name the same
    # single place, a different, unrelated marker cannot implement that answer.
    from .semantic_vocabulary import compact, named_features
    named_places = [p for p in places if getattr(p,'name',None) and hasattr(p,'aliases')]
    explicit = named_features(prompt,named_places)
    spoken = named_features(data['reply'],named_places)
    names = {compact(p.name) for p in explicit}
    if (getattr(selected,'name',None) and len(names)==1 and names=={compact(p.name) for p in spoken}
            and all(p.id != selected.id and getattr(p,'parent_id',None) != selected.id
                    and getattr(selected,'parent_id',None) != p.id
                    and compact(p.name) not in compact(selected.name)
                    and compact(selected.name) not in compact(p.name) for p in explicit)):
        raise ValueError(f'발화와 답변의 장소 {explicit[0].name}와 선택한 지도 대상 {selected.name}이 다릅니다. 지도 ID를 다시 확인하세요.')
    return {**data, 'category': '', 'nearest': False, 'question': data['question'] or prompt}
