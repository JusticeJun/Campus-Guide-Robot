"""Resolve facility descriptions without turning location phrases into scan regions."""
import re
from .semantic_vocabulary import compact, KINDS, named_features, requested_kind


def ends_conversation(text):
    """Only explicit closing utterances, never thanks alone or embedded tasks."""
    text=re.sub(r'[\s,.!?~。？！]','',text)
    return bool(re.fullmatch(r'(?:(?:고마워요?|감사합니다|수고했어|수고하셨어요))?(?:이제됐어|이제됐어요|오늘은여기까지|여기까지할게|대화(?:를)?(?:끝낼게|마칠게|종료해줘|종료할게|끝)|다음에보자|다음에봐요|잘가|잘가요|안녕히계세요)',text))


def request_scope(text, places=()):
    text=re.sub(r'그\s*(주변|근처|외곽|둘레)', r'그곳 \1', text)
    text=re.sub(r'아까\s*(?:말한|말했던|얘기한|이야기한)\s*(?:데|곳)', '그곳', text)
    # A complete known place before "말고/대신" is explicitly rejected. Only
    # drop it when a named replacement AND a new supported action follow;
    # don't discard arbitrary clauses, conditions or unnamed alternatives.
    for place in places:
        for name in sorted([place.name,*place.aliases],key=len,reverse=True):
            if not name:continue
            pattern=r'^\s*'+r'\s*'.join(re.escape(c) for c in compact(name))+r'\s*(?:은|는|이|가|을|를)?\s*(?:말고|대신)\s*(.+)$'
            match=re.fullmatch(pattern,text)
            if match and named_features(match[1],places) and physical_task(match[1]):
                text=match[1]
                break
    # A local objective correction must not retain the explicitly rejected task.
    text=re.sub(r'(?:분석|촬영|사진\s*찍기?)\s*(?:하지|하지는|은|는)?\s*말고\s*|사진(?:은|이)?\s*필요\s*없고\s*','',text)
    return re.sub(r'(?:빈\s*자리(?:\s*확인)?|자리\s*(?:있는지|확인)|영업\s*(?:여부|확인)|입구\s*막힘(?:\s*확인)?)\s*(?:은|는|이|가)?\s*말고\s*','',text)


def unsupported_action(text):
    return bool(re.search(r'날아서\s*(?:가|이동)|비행해서|순간\s*이동|텔레포트|사다\s*줘|사\s*와\s*줘|배달해\s*줘|들고\s*와\s*줘|(?:차|차량|자동차)를?\s*(?:옮겨|치워|운전해)|계단.*(?:올라|내려)|건물\s*(?:안|내부)으로\s*들어',text))


def plan_refinement(plan,text,places):
    """Bind a bounded camera/approach correction to the pending mission, not web search."""
    if not plan or plan.get('mission_id') or plan.get('approval') not in ('destination_pending','pending','revision_requested'):
        return None
    if unsupported_action(text) or re.search(r'취소|그만|하지\s*마|가지\s*마|찍지\s*마|검색|인터넷|웹|언제|역사|설립|방법|뜻|의미|가능|할\s*수|만약|라면|사진.*분석',text):
        return None
    if not re.search(r'중앙|가운데|정면|가까이|가깝게|멀리|떨어져|구도|바라보|바라봐|방향|똑바로|비스듬|기울',text):return None
    if not re.search(r'확인|바라|찍|촬영|봐|보이|보여|조금|더',text):return None
    decision=plan['decision'];target=decision.get('place_id')
    named=named_features(text,places)
    selected=next((p for p in places if p.id==target),None)
    allowed={target,getattr(selected,'parent_id','')}
    if named and any(p.id not in allowed for p in named):return None
    if decision['task'] not in ('inspect','photograph'):return None
    # Generic '카페 정면' may refer to the current entrance's parent, but
    # '벤치 중앙' is a different object and must go through target resolution.
    kind=requested_kind(text)
    allowed_kinds={getattr(p,'category',getattr(p,'kind',None)) for p in places if p.id in allowed}
    if 'building_entrance' in allowed_kinds:allowed_kinds.add('entrance')
    if kind and kind not in allowed_kinds:return None
    if re.search(r'말고|대신|빈\s*자리|영업|쓰레기|문구|읽어',text):return None
    original=(decision.get('question') or plan['request']).split(' · 관찰 구도 수정:',1)[0]
    adjustment=text
    old=decision.get('view_adjustment','')
    # Carry accepted view constraints across follow-ups, but do not resolve a
    # vague new direction by silently reusing the previous direction.
    if re.search(r'중앙|가운데|정면|똑바로|가까이|가깝게|멀리|떨어져|자세히',text):
        if re.search(r'중앙|가운데|정면|똑바로',old) and not re.search(r'중앙|가운데|정면|똑바로',text):
            adjustment+=' · 정면을 바라보기'
        if not re.search(r'가까이|가깝게|자세히|멀리|떨어져',text):
            distances=re.findall(r'가까이|가깝게|자세히|멀리|떨어져',old)
            if distances:adjustment+=' · '+distances[-1]
    return {**decision,'question':original,'view_adjustment':adjustment,
            'reply':'같은 장소의 관찰 구도를 바꿔서 다시 계획할게요.'}


def parking_refinement(plan, text, places):
    """A route/timing correction retains the explicitly selected parking lot."""
    if not plan or plan.get('mission_id') or plan.get('approval') not in ('destination_pending','pending','revision_requested'):
        return None
    if re.search(r'취소|그만|하지\s*마|검색|언제|역사|설립|만약|라면|말고|대신',text) or unsupported_action(text):
        return None
    decision=plan['decision'];target=decision.get('place_id')
    selected=next((p for p in places if p.id==target),None)
    kind=getattr(selected,'category',getattr(selected,'kind',None))
    if kind not in ('parking','parking_section') or decision.get('task') not in ('inspect','photograph'):
        return None
    named=named_features(text,places)
    if any(p.id not in (target,getattr(selected,'parent_id','')) for p in named):return None
    if not re.search(r'일직선|직선|쭉|주차열|통로.*따라|나와서|나가서|나온\s*뒤|나간\s*(?:뒤|다음)|벗어(?:나|난)|빠져나|밖.*(?:분석|추론)|(?:분석|추론).*밖|주행\s*후',text):return None
    return {**decision,'execution_adjustment':{'prefer_straight':True,'analysis_after_exit':True},
            'reply':'같은 주차장을 기준으로 이동 순서를 바꿔 볼게요. 촬영을 마치고 밖으로 나온 뒤 분석할게요.'}


def feedback(prompt):
    text=compact(prompt).rstrip('.!?~')
    return bool(re.fullmatch(r'(?:오|와|오호|오오)?(?:좀|정말|진짜|생각보다|많이|아주)?(?:답변|응답|반응|속도)?(?:이|가)?(?:좀|정말|진짜|엄청|꽤)?(?:빠르네|빠른데|빨라졌네|빨라|느리네|느린데|느려|좋네|좋은데|괜찮네|잘하네)(?:요)?',text))


def physical_task(text):
    text=request_scope(text)
    if unsupported_action(text):return None
    if re.search(r'하지\s*마|하지\s*말|가지\s*마|찍지\s*마|가면\s*안|가지\s*말|(?<!지나)갈\s*수|(?<!통과)할\s*수|(?:이동|촬영|주행)이?\s*가능|언제|역사|설립|검색|운영시간|인터넷|홈페이지|웹에서|만약|라면|한다면|가라고\s*하면',text):return None
    clean=compact(text)
    if re.search(r'(?:사진만|촬영만)(?:좀|한번|한장)?(?:찍|해|부탁)',clean):return 'photograph'
    if re.search(r'확인.*(?:해|줘|하라고)|살펴|영업\s*중|자리.*있|빈\s*자리|막혔|막혀|봉쇄|분석해|문\s*(?:이\s*)?열었|봐\s*줘',text):return 'inspect'
    if re.search(r'(?:자리|공간).*(?:남|비어|없|널널)|꽉찼|앉을.*(?:있|없)|(?:막힌|막히|지나갈|통과할).*?(?:보고|봐|확인)|(?:보고와|봐봐|봐바|봐주라|봐줄래|봐줄수있어|둘러봐|둘러보고(?:와)?|살펴보고|탐색해(?:줘|봐|줄래)|찾아봐줘|알아봐줘|확인좀|확인부탁|읽어줘)(?:요|용|좀)?[.!?~。？！]*$',clean):return 'inspect'
    if re.search(r'찍어\s*줘|촬영해\s*줘',text) or re.search(r'(?:찍어와|찍어주라|찍어줄래|찍어줄수있어|찍어서보여줘|사진(?:좀|한장)?부탁해)(?:요|용)?[.!?~。？！]*$',clean):return 'photograph'
    if re.search(r'가\s*줘|가\s*주세요|(?:이동|주행)해\s*(?:줘|주세요|달라고)|주행하라고',text):return 'navigate'
    if re.search(r'(?:(?:가|이동해|주행해)(?:주라|줄래|줄랭|줄수있(?:어|나요|을까)|주실수있나요)|가자|가보자|가봐(?:줘)?|갑시다|데려다줘|데려가줘|(?:이동|주행)(?:좀)?부탁(?:해|할게)|ㄱㄱ|고고)(?:요|용|좀)?[.!?~。？！]*$',compact(text)):
        return 'navigate'
    return None


def observation_objective(text):
    clean=compact(text)
    if re.search(r'읽|문구|적혀|쓰여|안내내용',clean):return 'read_text'
    if re.search(r'빈자리|남는자리|자리.*(?:있|남|비어|없|널널)|공간.*(?:남|비어|있)|꽉찼|앉을.*(?:있|없)|여유',clean):return 'availability'
    if re.search(r'막혔|막혀|막힌|막히|봉쇄|통행|지나갈|통과할',clean):return 'blockage'
    if re.search(r'쓰레기|청소',clean):return 'litter'
    return 'inspect'


def previous_request(history):
    """Only resume a physical request in the uninterrupted clarification thread."""
    for item in reversed(history or []):
        if item['role']!='user':continue
        text=item['content']
        if re.search(r'취소|그만|하지\s*마|하지\s*말|가지\s*마|찍지\s*마',text):return None
        task=physical_task(text)
        if task:return task,text
        if re.search(r'언제|설립|역사|누구|검색|마스코트|날씨',text):return None
    return None


def facility_description(prompt,places):
    # The named object after "between/in front of ..." is the target. A bare
    # "between two buildings" remains a spatial scan, not a facility lookup.
    clean=compact(prompt)
    pattern=r'(?P<locator>사이|정문쪽|정문앞|앞|옆|쪽)(?:에(?:있는)?|의)?(?P<kind>주차장|주차구역|벤치|자전거보관소|흡연구역|자판기)'
    match=re.search(pattern,clean)
    if not match:return None
    kind=next(k for k,words in KINDS.items() if match['kind'] in words)
    candidates=[p for p in places if getattr(p,'category',getattr(p,'kind',None))==kind]
    hits=[]
    noise={'사이','정문','주차장','주차구역','입구','앞','옆','쪽','카페','벤치','있는','구역'}
    for p in candidates:
        terms={term for name in [p.name,*p.aliases] for term in re.findall(r'[가-힣A-Za-z0-9]+',name)
               if len(term)>1 and term not in noise and term not in KINDS[kind]}
        if not terms:continue
        term='(?:'+'|'.join(re.escape(compact(t)) for t in sorted(terms,key=len,reverse=True))+')'
        # At most two adjacent landmarks identify a side or the space between them.
        pair=term+r'(?:이랑|랑|와|과|하고|및|[·ㆍ,])?'+term
        anchors=re.search(r'(?:'+pair+'|'+term+r')$',clean[:match.start()])
        if not anchors:continue
        matched=set(re.findall(term,anchors[0]))
        if match['locator']=='사이' and len(matched)<2:continue
        hits.append((len(matched),p,anchors.start()))
    if not hits:return None
    best=max(n for n,_,_ in hits);winners={p.id:(p,start) for n,p,start in hits if n==best}
    if len(winners)!=1:return None
    target,start=next(iter(winners.values()))
    # Keep the objective and spatial qualifiers on either side of the name.
    rewritten=clean[:start]+target.name+clean[match.end():]
    return target,rewritten


def grounded_question(prompt,place,places,history):
    prompt=request_scope(prompt)
    descriptive=facility_description(prompt,places)
    current=descriptive[1] if descriptive and descriptive[0].id==place.id else prompt
    # Noun-phrase answers identify the target of a previous action; they do not
    # replace vacancy/blockage/read-text/etc. with a generic "inspect" request.
    fragment=not physical_task(prompt) and (descriptive or re.search(r'말이야|말하는|말한|거야|이야[.!?\s]*$',prompt))
    previous=previous_request(history) if fragment else None
    if not previous and physical_task(prompt)=='inspect' and re.search(r'거기|그곳|그쪽|그\s*(입구|시설|건물|벤치|주차장)',prompt) and not re.search(r'영업|자리|막혀|막혔|봉쇄|쓰레기|흡연|읽|혼잡',prompt):
        previous=previous_request(history)
    if previous:
        question=previous[1]
        for old in named_features(question,places):
            for name in sorted([old.name,*old.aliases],key=len,reverse=True):
                question=question.replace(name,place.name)
        # Locator was used only for identity. Do not feed it to geometry again.
        scope=re.sub(r'(말이야|말하는거잖아|말하는거야|말한거야)[.!?\s]*$','',current).strip()
        return scope+' · '+question
    return current


def planning_feedback(error):
    if str(error).startswith(('정문·후문 주변을','주차장을 나온 뒤','주차장 밖','선택한 도착점','직접 찍은 도착점','지도 안에서 살펴볼','찍어 주신 곳은 장애물','대상을 가운데에 둘지','그린 구간에 확인된','탐색 구간을 조금')):return str(error)
    """Translate planner failures into next steps; keep internal details in logs."""
    text=str(error)
    if '별도 주행·매핑 노드' in text:
        return '다른 주행·지도 작업이 실행 중이라 요청 해석을 시작하지 못했어요. 그 작업을 종료한 뒤 다시 요청해 주세요. 아직 출발하지 않았어요.'
    if any(w in text for w in ('바라보는 기준','방향을 어떻게')):
        return '어느 쪽으로 바라볼지 아직 확실하지 않아요. 입구 정면을 볼지, 다른 시설 쪽을 볼지 알려주시겠어요?'
    if any(w in text for w in ('하위 시설','검증','관찰 대상이 없습니다')):
        return '말씀하신 곳의 정확한 위치를 아직 찾지 못했어요. 어느 건물이나 입구 근처인지 조금 더 알려주시겠어요?'
    if any(w in text for w in ('포즈','관측이 필요','경로','no path','planner','빈 공간')):
        return '그 구도로 안전하게 이동해서 볼 수 있는 위치와 길을 아직 찾지 못했어요. 조금 더 넓은 범위에서 살펴봐도 괜찮을까요?'
    if any(w in text for w in ('거리 지정','반경')):
        return '그 거리 조건은 아직 정확히 적용하기 어려워요. 우선 더 가까이에서 볼지, 조금 떨어져서 볼지 알려주시겠어요?'
    if any(w in text for w in ('너무 넓','너무 많','전체 범위','두 장소','여러 장소')):
        return '살펴볼 범위를 조금 좁혀야겠어요. 먼저 확인할 장소나 구간 하나를 골라 주시겠어요?'
    if '미리보기 모드' in text:
        return '지금은 경로를 미리 확인하는 상태라 실제로 출발할 수 없어요. 주행 연결이 준비되면 다시 허가해 주세요.'
    if any(w in text for w in ('GUIDED','시동','준비 상태')):
        return '아직 출발할 준비가 안 됐어요. 지도에서 계획을 확인한 뒤 주행 준비가 되면 허가해 주세요.'
    if any(w in text for w in ('모델','API','연결','응답','시간','카메라','보정')):
        return '지금은 필요한 정보를 받아오지 못했어요. 아직 이동하거나 촬영하지 않았고, 잠시 뒤 다시 시도해 주세요.'
    return '이번에는 계획을 끝까지 만들지 못했어요. 아직 출발하지 않았어요. 확인할 장소와 원하는 모습을 조금 더 설명해 주시겠어요?'



def asks_observation_result(text):
    clean=compact(text)
    if re.search(r'가서|이동해|촬영해|찍어|확인해|살펴봐|검색|언제',clean):return False
    return bool(re.search(r'자리|비어|영업|열려|막혀|막혔|통행|혼잡',clean) and
                re.search(r'다는거|단거|라는거|라는뜻|다는뜻|단말|있어없어|확인한거',clean))


_ACTION_QUESTION = '으로 이해했어요. 이동만 할까요, 사진만 찍을까요, 현장 상태를 확인할까요?'


def action_question(prompt, places):
    """Keep a known destination when only the requested action is unresolved."""
    if physical_task(prompt) or unsupported_action(prompt):return None
    if re.search(r'취소|그만|가지|하지|찍지|만약|라면|한다면|갈\s*수|할\s*수|언제|역사|설립|누구|검색|뜻|설명|왜|어디',prompt):return None
    from .semantic_vocabulary import entrance_targets
    qualified=entrance_targets(prompt,places)
    candidates=qualified if qualified is not None else named_features(prompt,places)
    names={p.name for p in candidates}
    if len(names)!=1:return None
    name=next(iter(names))
    if qualified is not None:
        label=next(iter(set(re.findall(r'정문|후문',prompt))), '')
        if label and label not in name:name+=' '+label
    return '대상은 '+name+_ACTION_QUESTION


def action_answer(prompt, places, history):
    """A short task answer is scoped to our pending task question.

    No destination is guessed, no unrelated old request is resumed, and the
    original spatial/purpose wording reaches the normal grounding/planner.
    """
    original=None
    for index in range(len(history or [])-1,-1,-1):
        item=history[index]
        if item['role']!='assistant' or not item['content'].startswith('대상은 '):continue
        candidate=next((m['content'] for m in reversed(history[:index]) if m['role']=='user'),None)
        if not candidate or action_question(candidate,places)!=item['content']:continue
        # Brief social exchanges do not erase the pending question. Any new
        # task/topic/cancellation does; never revive an older mission past it.
        later=[m['content'] for m in history[index+1:] if m['role']=='user']
        if any(not (feedback(t) or re.fullmatch(r'안녕(?:하세요)?|고마워(?:요)?|감사합니다',compact(t).rstrip('.!?~'))) for t in later):return None
        original=candidate
        break
    if original is None:return None
    clean=compact(prompt).rstrip('.!?~。？！')
    choices={
        '이동해줘':r'(?:그냥)?(?:이동만|이동|주행만|주행|가는거)(?:해줘|해주세요|이야|요)?',
        '사진만 찍어줘':r'(?:그냥)?(?:사진만|촬영만)(?:찍어줘|해줘|해주세요|이야|요)?',
        '확인해줘':r'(?:현장|상태)?확인(?:만)?(?:해줘|해주세요|이야|요)?',
    }
    suffix=next((action for action,pattern in choices.items() if re.fullmatch(pattern,clean)),None)
    if not suffix:return None
    return original+' · '+suffix
