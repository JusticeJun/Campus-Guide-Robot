"""Historical semantic rule router for archived test fixtures only."""
import re
from campus_mission.semantic_vocabulary import named_features, requested_kind, compact as compact_description


def ground_intent(data, prompt, places, history):
    from campus_mission.dialogue_grounding import unsupported_action,request_scope,physical_task
    original_prompt=prompt
    prompt=request_scope(prompt,places)
    if prompt!=original_prompt and physical_task(prompt):
        action=physical_task(prompt);matches=named_features(prompt,places)
        preferred=[p for p in matches if p.id.startswith('sem_')==(action!='navigate')]
        matches=preferred or matches
        if len(matches)==1:
            data={**data,'task':action,'place_id':matches[0].id}
    if unsupported_action(prompt):
        return dict(task='chat',place_id='',category='',nearest=False,question='',
                    reply='그 작업은 제가 할 수 없어요. 대신 갈 수 있는 길로 이동하거나 현장을 사진으로 살펴볼 수 있어요.')
    if re.search(r'(?:가지|하지|찍지)\s*마(?:[.!?\s]|$)',prompt):
        return dict(task='cancel',place_id='',category='',nearest=False,question='',reply='알겠어요. 그 요청으로는 움직이지 않을게요.')
    from campus_mission.dialogue_grounding import physical_task
    if physical_task(prompt) and re.search(r'좌측|우측|왼쪽|오른쪽',prompt):
        return dict(task='clarify',place_id='',category='',nearest=False,question='',reply='어느 쪽인지 지도에서 같이 확인해 볼까요? 바라보는 방향에 따라 좌우가 달라요.')
    from campus_mission.semantic_vocabulary import entrance_targets
    action=physical_task(prompt) or (data['task'] if data['task'] in ('navigate','photograph','inspect') else None)
    if action and re.search(r'만약|라면|한다면|가라고\s*하면|하지\s*말|가지\s*말|가면\s*안',prompt):
        return dict(task='clarify',place_id='',category='',nearest=False,question='',reply='조건이나 하지 말라는 말씀을 실제 실행 요청으로 바꾸지는 않을게요. 지금 원하는 작업이 있다면 알려주세요.')
    qualified=entrance_targets(prompt,places) if action else None
    if qualified is not None:
        if len(qualified)!=1:
            return dict(task='clarify',place_id='',category='',nearest=False,question='',
                        reply='말씀하신 정문·후문을 하나의 위치로 확인하지 못했어요. 다른 출입구로 대신 정하지 않고, 지도에서 원하시는 입구를 표시해 주시면 이어서 계획할게요.')
        data={**data,'task':action,'place_id':qualified[0].id}
    onsite=(physical_task(prompt) and requested_kind(prompt) and
            not re.search(r'어제|지난|작년|예전|사진|기록|웹|인터넷|검색|만약|라면|한다면|확인했|찍었|촬영했|도착했|이미',prompt))
    if data['task'] in ('search','status','chat') and onsite:
        # An uncertain on-site request needs target confirmation, not a web
        # answer presented as current physical evidence. Do not auto-execute it.
        matches=named_features(prompt,places)
        measured=[p for p in matches if p.id.startswith('sem_')]
        matches=measured or matches
        if len(matches)==1:
            data={**data,'task':physical_task(prompt),'place_id':matches[0].id}
        else:
            return dict(task='clarify',place_id='',category='',nearest=False,question='',reply='어느 곳을 직접 살펴볼까요? 지도에서 같이 확인해 봐요.')
    # Execution claims belong to the executor, never model-generated chat.
    if data['task'] in ('chat', 'clarify', 'locate') and re.search(
            r'(도착|촬영|이동|완료|분석|시작|취소|확인)(했습니다|했어요|하였습니다)|사진을?\s*찍었습니다|확인해\s*보니|가\s*보니|보고\s*왔|살펴\s*봤', data['reply']):
        data = {**data, 'task':'clarify' if onsite else 'status',
                'reply':'아직 현장을 확인하지 않았어요. 어느 곳을 살펴볼지 지도에서 같이 확인해 볼까요?'}
    if data['task']=='clarify':
        from campus_mission.dialogue_grounding import action_question
        focused=action_question(prompt,places)
        if focused:data={**data,'reply':focused}
    if data['task'] in ('chat', 'status', 'clarify', 'cancel'):
        # Small local models may quote internal catalogue details despite the
        # prompt. Keep ordinary clarification about the user's destination;
        # never turn it into a menu of unrelated places. Explicit catalogue
        # questions remain answerable.
        internal = re.search(r'등록|place_id|YAML|configured|registered', data['reply'], re.I)
        asked_internal = re.search(r'등록|목록|설정|YAML|갈\s*수\s*있는\s*(곳|장소)', prompt, re.I)
        if internal and not asked_internal:
            reply = ('말씀하신 곳의 위치를 아직 확실히 알지 못해 바로 출발하기는 어려워요. '
                     '어느 건물이나 입구 근처인지 알려주시겠어요?' if data['task'] == 'clarify' else
                     '한 장소로 이동하거나, 사진을 찍고 그곳의 눈에 보이는 상태를 확인해 드릴 수 있어요.')
            data = {**data, 'reply':reply}
        return {**data, 'place_id':'', 'category':'', 'nearest':False, 'question':''}
    if data['task'] not in ('navigate', 'photograph', 'inspect', 'locate'):
        return data

    def named(text):
        text = re.sub(r'\s+', '', text).casefold()
        matches = [(len(re.sub(r'\s+', '', name)),p.id) for p in places for name in [p.name,*p.aliases]
                   if name and re.sub(r'\s+', '', name).casefold() in text]
        longest = max((n for n,p in matches), default=0)
        return {p for n,p in matches if n==longest}


    def clarify(message):
        return {'task':'clarify','place_id':'','category':'','nearest':False,'question':'','reply':message}

    if re.search(r'가지\s*마|하지\s*마|찍지\s*마|이동하지|하지\s*말|찍지\s*말|(?<!지나)갈\s*수|가능한가', prompt):
        return clarify('이 요청으로는 이동을 시작하지 않겠습니다. 실행하려면 장소와 할 일을 명확히 알려주세요.')
    if re.search(r'좌측|우측|왼쪽|오른쪽', prompt):
        candidates = [p.name for p in places if p.category=='entrance' and any(n in prompt for n in ['누리관','카페']) and any(n in p.name for n in ['누리관','카페'])]
        return clarify((candidates[0]+'를 말씀하시나요?') if len(candidates)==1 else '어느 장소와 연결된 출입구인가요? 바라보는 방향에 따라 좌우가 달라집니다.')
    from campus_mission.dialogue_grounding import facility_description, grounded_question,physical_task,previous_request
    description=facility_description(prompt,places)
    if description:
        target,canonical=description
        data={**data,'place_id':target.id}
        previous=previous_request(history)
        if not physical_task(prompt) and previous:
            data={**data,'task':previous[0]}
        # Use the location phrase for identity, then compile remaining scope.
        prompt_for_binding=canonical
    else:
        if re.search(r'(사이에|정문쪽|앞에).*?(주차장|벤치|흡연구역|자판기)',compact_description(prompt)):
            return clarify('말씀하신 위치 설명에 해당하는 시설을 하나로 특정하지 못했습니다. 시설 이름이나 다른 연결 장소를 알려주시겠어요?')
        prompt_for_binding=prompt
    ids = named(prompt_for_binding)
    semantic_ids={i for i in ids if i.startswith('sem_')}
    if data['task'] in ('inspect','photograph') and semantic_ids:
        # A legacy button destination may share a name with a measured object.
        # Observation requests must use geometry, not its old fixed arrival pose.
        ids=semantic_ids
        if len(ids)==1 and not data['place_id'].startswith('sem_'):
            data={**data,'place_id':next(iter(ids))}
    elif data['task']=='navigate':
        legacy_ids={i for i in ids if not i.startswith('sem_')}
        if legacy_ids:ids=legacy_ids
    if qualified is not None:
        ids={p.id for p in qualified}
        data={**data,'place_id':qualified[0].id}
    if '사이' in prompt and not description:
        anchors=named_features(prompt,places)
        if len(anchors)==2 and data['place_id'] in {p.id for p in anchors}:
            ids={data['place_id']}
    confirmed_question = None
    if not ids and re.fullmatch(r'\s*(네|예|응|맞아|맞아요|맞음|그래|그거야)[.!\s]*',prompt):
        previous=(history or [])[-1:]
        if previous and previous[0]['role']=='assistant' and re.search(r'말씀하시나요|맞나요|맞습니까',previous[0]['content']):
            ids=named(previous[0]['content'])
            original=next((h['content'] for h in reversed((history or [])[:-1]) if h['role']=='user'),'')
            confirmed_question=re.sub(r'좌측|우측|왼쪽|오른쪽','',original)
    if not ids and re.search(r'거기|그곳|그\s*장소|같은\s*곳|그쪽|그\s*(건물|입구|시설|벤치)', prompt):
        for item in reversed(history or []):
            ids = named(item['content'])
            if ids:
                break
    selected = next((p for p in places if p.id==data['place_id']), None)
    if selected and len(ids)==1 and getattr(selected,'parent_id','') in ids and re.search(r'주변|둘레|근처|인근|외곽|[동서남북](쪽|측|편)',prompt):
        data={**data,'place_id':next(iter(ids))}
        selected=next(p for p in places if p.id==data['place_id'])
    desired = 'entrance' if re.search(r'영업|문이|문을',prompt) else requested_kind(prompt)
    if not ids and selected and selected.id.startswith('sem_') and desired==selected.category:
        category_targets=[p for p in places if p.id.startswith('sem_') and p.category==desired]
        if len(category_targets)==1:ids={selected.id}
    if selected and getattr(selected,'parent_id','') in ids and selected.category==desired:
        ids={selected.id}
    if len(ids) == 1 and data['place_id'] in ids:
        place = next(p for p in places if p.id == data['place_id'])
        data = {**data, 'nearest':False, 'category':'', 'question':(confirmed_question+' · 확인 대상: '+place.name) if confirmed_question else grounded_question(prompt,place,places,history)}
        replies = {'navigate':f'{place.name}으로 이동을 준비하겠습니다.',
                   'photograph':f'{place.name}으로 이동해 대상을 바라보고 사진을 찍도록 준비하겠습니다.',
                   'inspect':f'{place.name}으로 이동해 사진을 찍고, 사진에 보이는 내용을 확인하도록 준비하겠습니다.',
                   'locate':data['reply']}
        data['reply'] = replies[data['task']]
        if place.id.startswith('sem_') and data['task'] in ('photograph','inspect'):
            data['reply']='요청하신 대상과 구간을 볼 수 있는 위치를 계산해 촬영을 준비하겠습니다.'
        return data
    if not ids and data['nearest'] and re.search(r'가까운|가까이|근처|주변|가장\s*가까', prompt):
        if any(p.category == data['category'] for p in places):
            return {**data, 'place_id':'', 'question':prompt,
                    'reply':'가까운 곳으로 이동해 요청하신 일을 하겠습니다.'}
    if not ids and desired=='parking':
        names=[p.name for p in places if p.category=='parking']
        if 1<len(names)<=3:
            purpose='주차장 빈자리를 확인하려는 요청으로 이해했습니다. ' if re.search(r'빈자리|자리|주차\s*가능',prompt) else ''
            return clarify(purpose+', '.join(names)+' 중 어느 주차장인가요?')
    return clarify('어느 장소를 말씀하시는지 조금 더 알려주시겠어요? 건물 이름이나 입구를 알려주시면 확인하겠습니다.')
