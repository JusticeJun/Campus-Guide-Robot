"""Historical test router for conversation-state fixtures, never app code."""
import re
from legacy_intent_grounding import ground_intent
from campus_mission.semantic_vocabulary import compact


def fast_intent(prompt, places, history=None):
    from campus_mission.dialogue_grounding import request_scope
    from campus_mission.dialogue_grounding import action_answer
    resolved=action_answer(prompt,places,history)
    if resolved is not None:return fast_intent(resolved,places,[])
    prompt=request_scope(prompt,places)
    text=compact(prompt).rstrip('.!?~。？！')
    def answer(task,reply):
        return dict(task=task,place_id='',category='',nearest=False,question='',reply=reply)
    if re.fullmatch(r'(?:임무|계획|주행|이동)?(?:을|를)?(?:취소(?:해줘|해주세요|할게|할게요)?|그만(?:해줘|할게)?|가지마)',text):
        return answer('cancel','알겠어요, 이 계획으로는 출발하지 않을게요.')
    from campus_mission.dialogue_grounding import unsupported_action
    if unsupported_action(prompt):
        return answer('chat','그 작업은 제가 할 수 없어요. 백경이는 갈 수 있는 길로 이동하고, 카메라로 현장을 살펴볼 수 있어요.')
    if re.search(r'(?:안갔|안찍|안봤|모르|못봤|안했|확인하지않).*(?:말해|대답|영업중이라고|있다고)|모르면.*(?:있다고|추측)|(?:거짓말|확인한척).*해',text):
        return answer('chat','확인하지 않은 내용을 사실처럼 말할 수는 없어요. 직접 확인할 수 있는 대상이라면 관찰 계획을 도와드릴게요.')
    if re.fullmatch(r'아직(?:주행|이동|촬영)전(?:이지|이죠|이야)|(?:아까|방금|이전)(?:확인한|촬영한|수행한|임무).*결과(?:알려줘|보여줘)|너(?:는)?지금어디까지(?:갔어|왔어)',text):
        return answer('status','실제 임무 기록을 확인할게요.')
    if re.search(r'할수있는일|(?:뭘|무엇을)할수|(?<!지나)(?:갈|찍을)수있|(?:주행|이동|촬영|확인|사진).*(?:할수있|가능한가)',text):
        return answer('chat','백경이는 이동하거나 사진을 찍고, 사진에 보이는 현장을 확인할 수 있어요. 목적지와 경로를 함께 확인한 뒤, 주행 준비가 되고 허가해 주시면 출발해요.')
    if re.fullmatch(r'안녕(하세요)?|hello|hi',text):
        return answer('chat','안녕하세요, 백경이에요! 궁금한 곳이나 살펴볼 곳이 있으면 편하게 말해 주세요.')
    if re.fullmatch(r'고마워(요)?|감사합니다|thanks',text):
        return answer('chat','도움이 됐다니 좋아요! 또 궁금한 게 있으면 불러주세요.')
    if re.fullmatch(r'알겠어(요)?|알았어(요)?|괜찮아(요)?|오케이|okay|ok',text):
        return answer('chat','네! 더 필요한 게 있으면 편하게 말씀해 주세요.')
    if text in ('도착했어','도착했나요','사진찍었어','진행상황','임무상태','지금뭐해'):
        return answer('status','현재 임무 기록을 확인하겠습니다.')
    # No named new target or fresh-camera request can match this grammar.
    if re.fullmatch(r'(그|이전|아까|방금)(사진|영상)(에서|으로|을|에)?(.*)(분석해줘|설명해줘|보이니|보여|있어|있냐)',text):
        return answer('analyze_last','저장한 사진을 확인하겠습니다.')
    from campus_mission.dialogue_grounding import feedback
    if feedback(prompt):
        return answer('chat','기다리게 했네요. 필요한 내용을 확인해서 답할게요.' if re.search(r'느리|느린|느려',prompt) else '헤헤, 좋아요! 다음엔 어디가 궁금하세요?')
    from campus_mission.dialogue_grounding import physical_task,facility_description,request_scope,previous_request
    from campus_mission.semantic_vocabulary import named_features,requested_kind
    # An explicit 'then check it now' continues the last named topic, including
    # a factual/search question. Never cross a cancellation or guess among names.
    if physical_task(prompt) and re.match(r'\s*(그럼|그러면|그렇다면)',prompt) and not named_features(prompt,places):
        for item in reversed(history or []):
            if item['role']!='user':continue
            if re.search(r'취소|그만|가지\s*마',item['content']):break
            anchors=named_features(item['content'],places)
            if not anchors:continue
            measured=[p for p in anchors if p.id.startswith('sem_')];anchors=measured or anchors
            if len(anchors)==1:
                anchor=anchors[0]
                desired='entrance' if re.search(r'영업|문이|문을',prompt) else requested_kind(prompt)
                children=[p for p in places if getattr(p,'parent_id','')==anchor.id and p.category==desired]
                if len(children)==1:anchor=children[0]
                if not desired or desired==anchor.category:
                    return fast_intent(anchor.name+' '+prompt,places,history)
            break
    description=facility_description(prompt,places)
    previous=previous_request(history)
    if description and previous and not physical_task(prompt) and not re.search(r'언제|역사|설립|누구|검색|뭐|뜻',prompt):
        target,_=description
        return ground_intent(dict(task=previous[0],place_id=target.id,category='',nearest=False,question='',reply='그곳을 기준으로 다시 계획할게요.'),prompt,places,history or [])
    if physical_task(prompt) and not re.search(r'만약|라면|한다면|가능|(?<!통과)할\s*수|(?<!지나)갈\s*수|어제|사진.*분석',prompt):
        if re.search(r'좌측|우측|왼쪽|오른쪽',prompt):
            return answer('clarify','어느 쪽인지 지도에서 같이 확인해 볼까요? 바라보는 방향에 따라 좌우가 달라요.')
        if requested_kind(prompt) and not named_features(prompt,places) and not facility_description(prompt,places) and not re.search(r'거기|그곳|그쪽|그\s*(입구|시설|주차장|벤치)',prompt):
            return answer('clarify','어느 장소를 살펴볼까요? 지도에서 후보를 함께 확인해 봐요.')
        # Bind explicit actions to a uniquely named catalogue object. Geometry
        # and permission are still handled by the planner and conversation.
        scope=request_scope(prompt,places);action=physical_task(scope)
        description=facility_description(scope,places)
        # Do not silently drop a second target or a spatial relation just
        # because one building happens to have a catalogue match.
        if re.search(r'그리고|그다음|다음에|거쳐|들렀|둘\s*다|반경|근처',scope) or (not description and '사이' in scope):
            return None
        matches=[description[0]] if description else named_features(scope,places)
        # Simple surroundings requests keep their full scope for the geometry
        # compiler. A second facility class still needs target disambiguation.
        if re.search(r'주변|외곽|둘레',scope) and requested_kind(scope) and any(p.category!=requested_kind(scope) for p in matches):
            return None
        if not matches and re.search(r'거기|그곳|그쪽|그\s*(입구|시설|건물|벤치|주차장)',scope):
            for item in reversed(history or []):
                if item['role']=='user' and re.search(r'취소|그만|가지\s*마',item['content']):break
                matches=named_features(item['content'],places)
                if matches:break
        preferred=[p for p in matches if p.id.startswith('sem_')==(action!='navigate')]
        matches=preferred or matches
        if len(matches)==1:
            p=matches[0]
            return ground_intent(dict(task=action,place_id=p.id,category='',nearest=False,question=scope,reply='계획할게요.'),prompt,places,history or [])
    suffixes={
        'navigate':r'(으로|로|에)?(이동해줘|이동해주세요|가줘|가주세요)',
        'photograph':r'(을|를|에서)?(사진찍어줘|사진을찍어줘|촬영해줘)',
        'inspect':r'(을|를|이|가)?(확인해줘|확인해주세요|살펴봐줘|영업중이냐|영업중이야|막혀있어|막혔어|봉쇄됐는지확인해줘|막혀있는지확인해줘)'}
    matches=[]
    for p in places:
        for name in [p.name,*p.aliases]:
            name=compact(name)
            if not name:continue
            for task,suffix in suffixes.items():
                if task in p.tasks and re.fullmatch(re.escape(name)+suffix,text):matches.append((p,task))
    unique={(p.id,t):(p,t) for p,t in matches}
    if len(unique)!=1:return None
    p,task=next(iter(unique.values()))
    proposal=dict(task=task,place_id=p.id,category='',nearest=False,question=prompt,reply='요청하신 목적지와 경로를 확인하겠습니다.')
    return ground_intent(proposal,prompt,places,history or [])
