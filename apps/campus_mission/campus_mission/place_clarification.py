"""Display-only location choices. Confirmation never verifies metric geometry."""
import re
import uuid
import math
from shapely.geometry import Point, LineString, Polygon
from .dialogue_grounding import physical_task, previous_request,unsupported_action
from .semantic_vocabulary import named_features, requested_kind, compact, entrance_targets


def build_choices(manager, text, history,candidate_ids=None,action=None,*,model_decision=False):
    if model_decision:
        if action not in ('navigate','photograph','inspect'):return None
        task, original = action, text
    else:
        if unsupported_action(text):return None
        previous=previous_request(history)
        task=physical_task(text)
        original=text if task else previous[1] if previous else text
        task=action or task or (previous[0] if previous else None)
    catalog=manager.catalog
    places=manager.intent_places() if candidate_ids else manager.intent_places(text,history)
    kind=requested_kind(text) or requested_kind(original)
    if re.search(r'좌측문|우측문|왼쪽문|오른쪽문|정문|후문',compact(text)):
        kind='entrance'
    anchors=named_features(text,places)
    candidates=[p for p in places if not kind or p.category==kind]
    if anchors and not candidate_ids:
        ids={p.id for p in anchors}
        related=[p for p in candidates if p.id in ids or getattr(p,'parent_id','') in ids or
                 any(compact(a.name) in compact(p.name) for a in anchors)]
        if not related:return None
        candidates=related
    if candidate_ids:
        by_id = {p.id:p for p in places}
        candidates = [by_id[id_] for id_ in candidate_ids if id_ in by_id]
    if not kind and not anchors and not candidate_ids:return None
    qualified=entrance_targets(text,places)
    if qualified is not None:
        allowed={p.id for p in qualified}
        candidates=[p for p in places if p.id in allowed and (not candidate_ids or p.id in candidate_ids)]
    candidates=list({p.id:p for p in candidates}.values())
    if not candidates or len(candidates)>5:return None
    return location_choices(catalog,candidates,original,task)


def location_choices(catalog,candidates,original,task):
    features={f.id:f for f in catalog.semantic.features()}
    options=[]
    categories = {p.category for p in candidates}
    category = next(iter(categories)) if len(categories) == 1 else None
    from .semantic_vocabulary import facility_name_parts
    label_parts = {p.id: facility_name_parts(p) for p in candidates} if category else {}
    for p in candidates:
        f=features.get(p.id);geometry=f.geometry if f else None;nearby=False
        if f and not geometry:
            parent=features.get(f.parent_id)
            geometry=parent.geometry if parent else None;nearby=True
        if geometry:
            shape={'Point':lambda:Point(geometry.points[0]),'LineString':lambda:LineString(geometry.points),'Polygon':lambda:Polygon(geometry.points)}[geometry.type]()
            point=shape.interpolate(.5,normalized=True) if geometry.type=='LineString' else shape.representative_point()
            position={'x':point.x,'y':point.y}
        elif not f:
            position={'x':p.observation_pose.x,'y':p.observation_pose.y}
        else:
            # No measured/display geometry means no invented map pin.
            position=None
        options.append({'id':p.id,'number':len(options)+1,'name':p.name,'position':position,
                        'approximate':(f.status!='verified' or nearby) if f else p.approximate,
                        'location_note':'건물 부근 · 세부 위치 미확인' if nearby and position else '지도 위치 미확인' if not position else ''})
        if category:
            other_parts = set().union(*(parts for key, parts in label_parts.items() if key != p.id))
            options[-1]['aliases'] = sorted(set(p.aliases) | (label_parts[p.id] - other_parts))
    from .plan_preview import planning_signature
    return {'id':uuid.uuid4().hex,'map_fingerprint':catalog.fingerprint,'signature':planning_signature(catalog),
            'request':original,'task':task,'options':options, **({'category':category} if category else {})}


def choice_objective(manager, request, task, selected, history, reviewed=None):
    """A place-only reply can narrow a choice without replacing the user's question."""
    if task != 'inspect' or physical_task(request):
        return request
    names = {compact(selected['name'])}

    def identifies_place(text):
        return compact(text).rstrip('.!~') in names or affirms_place(text, names)

    if not identifies_place(request):
        return request
    if not reviewed:
        # Old previews did not retain a separate objective. Only recover
        # across the recorded revision transaction and an explicit inspection
        # request addressed to the rover. An intervening user turn ends it.
        users = [(i,t['content']) for i,t in enumerate(history) if t['role']=='user']
        while users and identifies_place(users[-1][1]):
            users.pop()
        if len(users)<2:
            return request
        index, button = users.pop()
        notice = history[index+1] if index+1<len(history) else {}
        content = notice.get('content','')
        is_system_event = notice.get('role')=='system' or (notice.get('role')=='assistant' and content.startswith('[system event] '))
        if (button!='아니요, 수정할게요.' or not is_system_event or not content.removeprefix('[system event] ').startswith(
                '알겠어요, 이 계획으로는 출발하지 않을게요. 어느 장소나 구간이 달랐나요?')):
            return request
        reviewed = users[-1][1]
        if (physical_task(reviewed)!='inspect' or not re.search(
                r'(?:확인|살펴|관찰|분석|알아봐|보고\s*와).*?(?:줘|주세요|줄\s*(?:수\s*있|래)|해줄래|부탁)', reviewed)
                or re.search(r'번역|인용|라는\s*(?:말|문장)|[“”"「」]|(?:내가|제가|나는|저는).*?(?:할게|해볼|할래)', reviewed)):
            return request
    subjects = named_features(reviewed, manager.intent_places())
    if subjects and all(p.id == selected['id'] or compact(p.name) in names for p in subjects):
        return reviewed
    return request


class NearestFacilityChoice(ValueError):
    def __init__(self, pending):
        self.pending=pending
        super().__init__(pending['comparison_notice'])


def nearest_destination(manager, decision, text):
    """Compare labeled map pins without loading localization, cameras or Nav2."""
    from .location_readiness import position_known
    state=manager.bridge.state
    origin=dict(state['pose']) if position_known(state) else None
    catalog=manager.catalog
    task,category=decision['task'],decision.get('category')
    places=manager.intent_places()
    facilities=[p for p in places if p.category==category and task in p.tasks]
    named_reference=any(p.category!=category for p in named_features(text,places))
    if named_reference:
        # The nearest-category schema has no origin ID. Do not silently use
        # the rover when the user names another possible reference location.
        origin=None
    objective=decision.get('question') or text
    pending=location_choices(catalog,facilities,objective,task)
    options=pending['options']
    if not options:
        pending['comparison_notice']='요청한 작업이 가능한 시설 후보를 이 지도에서 찾지 못했어요. 목적지를 지도에 표시해 주세요.'
        raise NearestFacilityChoice(pending)
    for option in options:
        pin=option['position']
        if origin and pin:
            distance=math.hypot(pin['x']-origin['x'],pin['y']-origin['y'])
            option['pin_distance_m']=round(distance,1)
            option['location_note']=' · '.join(filter(None,[option['location_note'],f'지도 표시점까지 직선 약 {distance:.1f} m']))
    options.sort(key=lambda o:(o.get('pin_distance_m',math.inf),o['position'] is None,o['name'],o['id']))
    first=options[0]
    if origin and all('pin_distance_m' in o for o in options):
        # Selecting a destination waypoint binds exactly the registered pose.
        # Display-derived centroids may be far from an actual door or approach.
        if first['id'] in catalog.places and (len(options)==1 or first['pin_distance_m']<options[1]['pin_distance_m']):
            comparison={'method':'map_pin_straight_line','name':first['name'],'distance_m':first['pin_distance_m'],'candidates':len(options)}
            return {**decision,'place_id':first['id'],'category':'','nearest':False,'nearest_comparison':comparison}
    if named_reference:
        notice='요청에 다른 장소도 있어서 어느 위치를 기준으로 비교할지 확인이 필요해요.'
    elif not origin:
        notice='로버의 현재 위치를 확인할 수 없어 거리 순서를 정하지 않았어요.'
    elif 'pin_distance_m' not in first:
        notice='시설 표시점의 위치가 없어 거리를 비교할 수 없어요.'
    else:
        notice='위치가 있는 시설 표시점을 로버에서 직선으로 가까운 순서로 정리했어요. 주행 경로는 목적지를 정한 뒤 계산해요.'
    if len(options)>5:
        notice+=f' 후보 {len(options)}곳 중 5곳을 표시해요.'
        del options[5:]
    for number,option in enumerate(options,1):
        option['number']=number
    pending['comparison_notice']=notice+' 방문할 시설을 골라 주세요.'
    raise NearestFacilityChoice(pending)


def question(pending):
    if pending.get('reply'):
        return pending['reply']
    mapped=any(p['position'] for p in pending['options'])
    names=' · '.join(f"{p['number']}번 {p['name']}" for p in pending['options'])
    return (('지도에 후보를 표시해 뒀어요. '+names+'. 이쪽을 말씀하신 걸까요? ' if len(pending['options'])==1 else
             '어느 쪽인지 같이 확인해 볼까요? 지도에 후보를 표시해 뒀어요. '+names+'. ') if mapped else
            '정확한 지도 위치는 아직 모르겠어요. '+names+' 중 말씀하신 곳이 있나요? ')+\
           '번호를 고르거나 위치를 조금 더 알려주세요. 원하시면 지도에서 살펴볼 대상을 직접 표시해 주셔도 돼요.'+(' 점선 표시는 대략적인 장소 위치예요.' if any(p['position'] and p['approximate'] for p in pending['options']) else '')


def selection(pending,text,explicit=None):
    """Return a choice id, rejection, ambiguous acknowledgement, or no selection."""
    if explicit:
        if not pending or explicit['clarification_id']!=pending['id']:
            raise ValueError('이전 위치 확인은 끝났어요. 새로 표시된 후보를 골라주세요.')
        choice=explicit['choice_id']
        if choice!='none' and choice not in {p['id'] for p in pending['options']}:
            raise ValueError('표시된 후보 중에서 골라주세요.')
        return choice
    if not pending:return None
    clean=compact(text).rstrip('.!~?。？！')
    if clean in ('아니','아니야','아니에요','아니요','아니오','아뇨','둘다아니야','둘다아님','다아니야','모두아니에요','아닌데','ㄴㄴ','노노','취소','그만'):return 'none'
    if re.fullmatch(r'(?:(?:여기|거기|이곳|그곳|이쪽|그쪽)(?:는|가|은|이)?|여긴|거긴)(?:아니(?:야|에요|예요|요|다)|아닌데)',clean):return 'none'
    if clean in ('둘다','둘다맞아','둘다맞아요','모두','모두맞아','모두맞아요','둘중하나'):
        return 'ambiguous'
    # Normalize punctuation/ordinals only inside the bounded selection grammar.
    clean=re.sub(r'[,，:：]','',clean)
    for word,number in [('첫번째',1),('첫째',1),('두번째',2),('둘째',2),('세번째',3),('셋째',3),('네번째',4),('다섯번째',5)]:
        clean=re.sub(r'^(아니)?'+word,lambda m:(m[1] or '')+str(number)+'번',clean)
    match=re.fullmatch(r'(?:아니)?(?:\d+번말고)?(\d+)번(?:이야|야|이요|요|맞아|맞아요|으로|으로해줘|을말한거야)?',clean)
    if match:
        return next((p['id'] for p in pending['options'] if p['number']==int(match[1])),'ambiguous')
    # Users often repeat the displayed name after its number. Resolve that
    # complete answer against this choice list instead of asking the model to
    # reinterpret it as a new mission. Conflicting numbers/names need clarification.
    named_matches=[]
    suffix=r'(?:쪽(?:주차장)?)?' if pending.get('category')=='parking' else ''
    for option in pending['options']:
        labels={compact(option['name']), *(compact(alias) for alias in option.get('aliases',[]) if alias)}
        name='(?:'+'|'.join(re.escape(label.replace('·','')) for label in labels)+')'
        match=re.fullmatch(r'(?:아니)?(?:(\d+)번(?:인)?)?'+name+suffix+
            r'(?:(?:을|를)?(?:말한거야|말한거예요|말하는거야|말하는거예요)|말이야|말이에요|이다|입니다|이에요|예요|이야|야|이요|요|맞아|맞아요|맞음|으로해줘|로해줘)?',clean.replace('·',''))
        if match:
            named_matches.append((option, match[1]))
    if named_matches:
        matching_ids = [p['id'] for p, number in named_matches if not number or p['number'] == int(number)]
        return matching_ids[0] if len(matching_ids)==1 else 'ambiguous'
    match=re.fullmatch(r'(\d+)번(주차장|입구|벤치|흡연구역|자판기)(?:이야|이요|요)?',clean)
    if match:
        option=next((p for p in pending['options'] if p['number']==int(match[1])),None)
        return option['id'] if option and requested_kind(option['name'])==requested_kind(match[2]) else 'ambiguous'
    if clean in ('응','네','예','맞아','맞아요','맞음','그래','거기','그거야','ㅇㅇ','ㅇㅋ','오키'):
        return pending['options'][0]['id'] if len(pending['options'])==1 else 'ambiguous'
    return None


def confirmed_decision(manager,pending,choice,history=()):
    from .plan_preview import planning_signature
    if pending['map_fingerprint']!=manager.catalog.fingerprint or pending['signature']!=planning_signature(manager.catalog):
        raise ValueError('지도 정보가 바뀌었어요. 장소를 다시 알려주시면 확인할게요.')
    selected=next(p for p in pending['options'] if p['id']==choice)
    if pending.get('inferred'):
        from .map_reasoning import confirmed_candidate
        return confirmed_candidate(manager,pending,selected)
    # Resolve ambiguous relative labels only; retain blockage, vacancy, etc.
    objective=choice_objective(manager,pending['request'],pending['task'],selected,history,pending.get('reviewed_objective'))
    scope=re.sub(r'좌측|우측|왼쪽|오른쪽','',objective)
    decision={'task':pending['task'] or 'locate','place_id':choice,'category':'','nearest':False,
            'question':scope+' · 확인 대상: '+selected['name'],
            'reply':selected['name']+' 말씀이군요! 이곳을 기준으로 이어갈게요.'}
    if objective!=pending['request']:
        from .photo_policy import requested_quantity
        decision['photo_quantity']=requested_quantity(pending['task'],objective)
    return decision


def affirms_place(text, names, *, allow_bare=False):
    """Match a complete, positive statement about the previously displayed place."""
    answer = re.sub(r'[,，]', '', compact(text)).rstrip('.!。！~')
    answer = re.sub(r'^(?:아니요?|아뇨|응|네)(?=.+)', '', answer)
    yes = r'(?:맞아(?:요)?|맞았어(?:요)?|맞습니다|맞음)'
    if allow_bare and re.fullmatch(yes, answer):
        return True
    # Keep the remaining utterance bounded so an added entrance, question,
    # negation or instruction can never be mistaken for "keep the old pin".
    labels = sorted({compact(name) for name in names if name}, key=len, reverse=True)
    if not labels:
        return False
    label = '(?:' + '|'.join(map(re.escape, labels)) + ')'
    before = r'(?:방금|아까|처음(?:에)?|원래|이전(?:에)?)?'
    reference = r'(?:거기|여기|그곳|그쪽|그위치|그지점|그목적지|표시한곳|찍은곳|그자리)'
    particle = r'(?:이|가|은|는)?'
    return bool(re.fullmatch(
        before + '(?:' + reference + particle + yes + '(?:' + label + ')?|'
        + label + particle + yes + '|' + reference + particle + label + particle + yes + ')', answer))
