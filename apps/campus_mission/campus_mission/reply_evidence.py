"""Check explicit rover-action claims in a generated reply against this thread's facts."""
import re


# Match whole declarative clauses. A verb inside a quote, condition, question,
# third-person description or denial is not evidence of a first-person claim.
# The optional lead accepts short, subject-omitted Korean status statements.
_QUOTED = re.compile(r'“[^”]*”|‘[^’]*’|"[^"]*"|「[^」]*」|『[^』]*』|\x27[^\x27\n]*\x27')
_ACTOR = r'(?:(?:제가|저는|저도|내가|나는|나도|백경이(?:가|는|도|(?=\s))|로버(?:가|는|도))\s*)?'
_TIME = r'(?:(?:지금\s*막|지금은?|현재는?|막|방금|이제|이미|바로|먼저|곧|벌써|직접|새로|지난번에|그때|아까)\s*){0,3}'
# Restrict the optional location to one name (+ entrance qualifier), rather
# than swallowing an arbitrary prefix that could introduce another actor.
_PLACE = r'(?:(?P<place>[가-힣A-Za-z0-9]{1,24}?(?:\s+(?:정문|후문|입구|앞|옆))?)(?:에서|으로|까지|로|에|[을를]\s*향해)\s*)?'
_LEAD = r'\s*(?:(?:네|응|좋아요|알겠어요)\s*[,，]\s*)?(?:(?:하지만|다만)\s+)?'+_TIME+_ACTOR+_TIME+_PLACE+_TIME
_PAST = r'(?:어요|습니다|어|다|네요|답니다)'
_PHOTO = r'(?:사진(?:을|은|으로)?\s*(?:한\s*장\s*)?(?:찍었|찍어\s*왔)|사진(?:을|으로)?\s*(?:담았|남겼)|(?:사진을?\s*)?촬영(?:을\s*)?\s*(?:완료)?했)'+_PAST
_ANALYSIS = r'(?:현장|사진|영상)(?:을|를)?\s*분석(?:을)?\s*(?:완료)?했'+_PAST
_ARRIVAL = r'(?:도착했|도착하였|다녀왔)'+_PAST
_DEPARTED = r'(?:출발했|(?:주행|이동)(?:을)?\s*시작했)'+_PAST
_MOVING = r'(?:이동|주행)\s*중(?:이에요|이예요|예요|입니다|이야)'
_MOVING_RESULT = re.compile(_MOVING+r'$')
_START = r'(?:출발|(?:주행|이동)(?:을)?\s*시작)(?:합니다|해요|할게요|할게|해\s*드릴게요|하겠습니다|할\s*거예요)'
_MOVING_PREMISE = re.compile(_LEAD + r'(?:이동|주행)\s*중(?:이니까(?:요)?|이라서(?:요)?|이므로|에도\s*[^.!?]{0,30}준비해\s*두었)(?=[,，\s.!?。！？]|$|으니)')
# An immediate commitment in an otherwise conversational answer cannot be a
# description of a proposed mission. Keep conditional and indirect clauses out.
_CHAT_MOVEMENT = re.compile(_LEAD + r'(?:이동(?:해\s*드릴|할)게요|촬영할게요|사진(?:을)?\s*찍으러\s*갈게요|(?:이동|촬영)하겠습니다'
                            r'|(?:이동|출발|주행)(?:해서|하여|하고)\s*(?:[가-힣]+\s+){0,6}'
                            r'(?:살펴|확인해|알아|찍어)\s*(?:볼게요|보겠습니다|드릴게요))')
_IMMEDIATE = re.compile(r'지금|바로|먼저|곧|당장')
_PATTERNS = tuple((kind, re.compile(_LEAD + expr)) for kind, expr in (
    ('photo', _PHOTO), ('analysis', _ANALYSIS), ('arrival', _ARRIVAL),
    ('departed', _DEPARTED), ('moving', _MOVING), ('start', _START)))
_ENGLISH = tuple((kind, re.compile(pattern, re.I)) for kind, pattern in (
    ('photo', r'I (?:have (?:just |already )?taken|just took|took) (?:a|the) (?:photo|picture)'),
    ('arrival', r'I (?:have (?:just |already )?)?arrived'),
    ('departed', r'I (?:have (?:just |already )?)?(?:departed|started driving)'),
    ('moving', r"I(?: am|'m) (?:driving|on my way)(?: now)?"),
    ('start', r"I(?: will|'ll) (?:depart|start driving)(?: (?:right )?now)?")))
_CLAIMS = _PATTERNS + _ENGLISH
_FRESH = re.compile(r'지금|방금|새로|(?:^|\s)막\s|\bjust\b', re.I)
_PAST_TIME = re.compile(r'지난번에|그때|아까')
_MISSION_TASKS = {'navigate', 'photograph', 'inspect', 'select_candidate', 'confirm_destination', 'approve_drive'}
_SITE_RESULT = re.compile(
    r'(?:빈\s*자리|주차\s*공간|자리|좌석)(?:가|이|는|은)?\s*(?:많|남아\s*있|비어\s*있|없|있)'
    r'|(?:입구|통로|진입로|앞길|문)(?:가|이|는|은)?\s*(?:막혀\s*있|열려\s*있|닫혀\s*있|막혔)'
    r'|(?:카페|가게|매장)(?:가|이|는|은)?\s*(?:지금\s*)?영업\s*중'
    r'|(?:사람들?|인파|인원)(?:이|가|은|는)?\s*(?:아주\s*|정말\s*|별로\s*)?(?:많|적|없)')
_ASSERTION_END = re.compile(r'(?:어요|아요|네요|습니다|이에요|예요)(?:[\s~🚗💨🐳🐋✨💙]*)$')
_OPEN_CLAIM = re.compile(r'(?:영업\s*중(?:입니다|이에요|인\s*(?:것|듯)\s*같(?:아요|네요|습니다)|이?\s*(?:확실(?:해요|합니다)|맞(?:아요|습니다)))'
                         r'|영업하지\s*않는\s*상태(?:입니다|예요))\s*$')
_DOOR_VIEW = re.compile(r'문(?:이|은)\s*(?:활짝|굳게|조금|반쯤)?\s*(?:열려|닫혀)\s*있(?:고|어서|어요|네요|습니다)')
_PHOTO_PROMISE = re.compile(_LEAD+r'(?:사진(?:을)?\s*)?(?:찍었|촬영했)다고\s*(?:말|이야기|안내)(?:해\s*드릴게요|할게요|하겠습니다)')
_ALREADY_CONFIRMED = re.compile(r'(?:도착점|목적지|위치|지점)(?:이|가|는|은)?\s*맞(?:으?시니|으시니까|으므로|았으니)|'
                                r'(?:승인|허가|위치(?:를)?\s*확인)(?:을|를)?\s*해\s*주셨(?:으니|기에)')


_REVIEW_TARGET = re.compile(r'도착\s*(?:점|지|위치)|목적지|위치|지점|지도|(?:표시|제안)한\s*곳|이곳|여기|이\s*곳')


def destination_review_sentence(reply, target_name=''):
    for match in re.finditer(r'[^.!?。！？\n]+[.!?。！？]*',reply):
        sentence = match.group().strip()
        mentions_target = (target_name and ''.join(target_name.split()) in ''.join(sentence.split())
                           and re.search(r'맞|인가요|일까요',sentence))
        if (_REVIEW_TARGET.search(sentence) or mentions_target) and (re.search(r'[?？]',sentence) or
                re.search(r'맞(?:나요|을까요)|확인(?:해|하여|하셔|해\s*보시고)\s*(?:주세|보세|부탁)|확인\s*부탁',sentence)):
            return sentence
    return ''


def requests_destination_review(reply, target_name=''):
    return bool(destination_review_sentence(reply,target_name) or re.search(r'(?:맞(?:을까|나|죠)|괜찮을까)요?\s*[?？]',reply))


def map_information_sentence(reply, names, runtime):
    """Keep a model-written answer about a named map feature, separate from mission offers."""
    for match in re.finditer(r'[^.!?。！？\n]+[.!?。！？]*',reply):
        sentence = match.group().strip()
        compact = ''.join(sentence.split())
        if (any(''.join(name.split()) in compact for name in names)
                and re.search(r'지도|위치|알고|알아요|찾',sentence)
                and not re.search(r'이동|출발|도착|주행|촬영|찍어|갈게|가서|없|모르|몰라|못\s*찾|[?？]',sentence)
                and not reply_issue(sentence,'chat',runtime)):
            return sentence
    return ''


def supported_plan_sentence(reply, target_name, task, runtime, quantity):
    """A model-written proposal can accompany the UI's destination question."""
    if not target_name:
        return ''
    for match in re.finditer(r'[^.!?。！？\n]+[.!?。！？]*',reply):
        sentence = match.group().strip()
        photo_followup = task in ('inspect','photograph') and re.match(
            r'도착(?:\s*후|하면|한\s*(?:뒤|다음))\s*(?:에\s*)?(?:사진|카메라|영상)',sentence)
        if ((''.join(target_name.split()) in ''.join(sentence.split()) or photo_followup) and
                re.search(r'계획|제안|(?:할|릴|볼|갈)게요',sentence) and
                not re.search(r'지금|바로|이미|출발|허가|승인',sentence) and
                not reply_issue(sentence,task,runtime) and not quantity_issue(sentence,quantity,task)):
            return sentence
    return ''


def _statements(text):
    unquoted = _QUOTED.sub('〈인용〉', text or '')
    # A completed Korean statement can end with a comma before the next
    # sentence ("이동 중이에요, 도착 후 ..."). Check that claim on its own.
    unquoted = re.sub(r'(?<=[요다])\s*[,，]', '.', unquoted)
    return re.finditer(r'([^.!?。！？\n]+)([.!?。！？]*)', unquoted)


def unsupported_site_report(text, task, runtime):
    if (runtime or {}).get('new_observations') is True:
        return False
    for sentence in _statements(text):
        clause, ending = sentence.groups()
        if '?' in ending or '？' in ending:
            continue
        report = (runtime or {}).get('saved_analysis_report') or {}
        if (report.get('summary') and report['summary'] in clause
                and re.search(r'지난|아까|기록|예전|당시|저장된|사진(?:에는|에서|에선)',clause)
                and not re.search(r'지금|현재|실시간',clause)):
            continue
        if (_OPEN_CLAIM.search(clause) or _DOOR_VIEW.search(clause)) and not re.search(
                r'사용자님|친구가|말씀|이면|다면|(?:있는지|있을지|확인해\s*봐야)',clause):
            return True
        if task not in ('status','inspect','photograph','navigate') and not re.search(r'지금|현재',clause):
            continue
        for result in _SITE_RESULT.finditer(clause):
            # Only a direct assertion of the measured attribute. A subordinate
            # question/condition like "있는지 확인할까요" cannot match the ending.
            if _ASSERTION_END.fullmatch(clause[result.end():]):
                return True
    return False


def quantity_issue(text, requested, task='photograph'):
    if not requested:
        return ''
    from .photo_policy import requested_quantity, PhotoQuantityError
    try:
        claimed = requested_quantity(task, text)
    except PhotoQuantityError:
        claimed = {}
    if claimed is None:
        return ''
    same_scope = (claimed.get('scope') == requested['scope'] and claimed.get('count') == requested['count']
                  and ('total' not in claimed or requested.get('total') == claimed['total']))
    stated_total = claimed.get('scope') == 'total' and claimed.get('count') == requested.get('total')
    if not (same_scope or stated_total):
        return '답변의 사진 수량이 사용자가 요청한 수량과 다릅니다. 촬영 수량을 임의로 바꾸지 마세요.'
    return ''


# These details in an unsolicited factual answer can be checked against
# sources. Identifiers repeated from user speech are handled by the caller.
_FACT_DETAIL = re.compile(r'(?<!\d)(?:[1-2]\d{3}\s*년|\d+(?:[.,]\d+)?\s*%|https?://[^\s)]+)', re.I)


def factual_details(text):
    return {re.sub(r'\s+', '', item) for item in _FACT_DETAIL.findall(text or '')}


_GENERATION_NOTICE = re.compile(
    r'(?:^|[.!?。！？]\s*)(?:(?:죄송하지만|현재|지금은|모델이|제가)\s*[,，]?\s*)*'
    r'(?:대화\s*)?(?:답변|응답)(?:을|를)?\s*'
    r'(?:(?:생성|작성)(?:하(?:지\s*못|지\s*않|기\s*어렵)|할\s*수\s*없)|만들(?:지\s*못|\s*수\s*없))'
    r'(?:했(?:어요|습니다)|해요|습니다|어요|네요|습니다만)[.!。！\s]*(?=$|\s)')


def generation_notice(text):
    return _GENERATION_NOTICE.search(_QUOTED.sub(' ', text or ''))


def mixed_script_token(text):
    # An unquoted Han run embedded inside a Hangul word, not a bilingual
    # place name such as 서울(首爾), a quotation or a Latin acronym.
    return re.search(r'[가-힣][㐀-䶿一-鿿]{2,}[가-힣]', _QUOTED.sub(' ', text or ''))


def reply_issue(text, task, runtime):
    """Return a repair reason for a clear contradiction, or an empty string.

    This is a narrow output check, not an intent parser or proof of entailment.
    The vehicle-wide latest mission cannot license a claim about this thread.
    """
    runtime = runtime or {}
    if generation_notice(text):
        return '생성 절차에 대한 설명을 생략하세요. 확인 가능한 내용으로 직접 답하거나, 부족한 정보 한 가지를 물으세요.'
    if re.search(r'(?<![A-Za-z_])(?:confirm_destination|approve_drive|select_candidate|correct_origin|revise_plan|propose_mission)(?![A-Za-z_])',text or ''):
        return '내부 동작 이름을 사용자에게 보여주지 마세요. 화면에서 사용자가 할 수 있는 일을 한국어로 안내하세요.'
    if unsupported_site_report(text,task,runtime):
        return '실시간 현장 상태를 확인할 사진이나 관측 근거가 없습니다. 기록과 아직 확인할 일을 구별하세요.'
    mission = runtime.get('latest_conversation_mission') or {}
    state = mission.get('state')
    saved = runtime.get('saved_photos')
    moving = (state == 'navigating' and
              runtime.get('current_motion') in ('moving', 'driving', 'executing', 'running'))
    completed = state in ('succeeded', 'completed')
    evidence = {
        'photo': type(saved) is int and saved > 0,
        'analysis': bool(mission.get('analysis') or mission.get('result') or
                         runtime.get('completed_analysis') is True),
        'arrival': completed, 'departed': completed or moving, 'moving': moving,
    }
    # Retain a placeholder for quoted material so its contents or surrounding
    # words cannot accidentally become a new standalone assertion.
    for sentence in _statements(text):
        clause, ending = sentence.groups()
        if task in ('navigate','photograph','inspect') and _ALREADY_CONFIRMED.search(clause):
            return '새로 제안할 목적지는 아직 확인 전입니다. 사용자가 이미 위치나 출발에 동의했다고 전제하지 마세요.'
        if not moving and _MOVING_PREMISE.match(clause):
            return '현재 이 대화에서 주행 중이라는 기록이 없습니다. 제안과 실제 이동 상태를 구별하세요.'
        if '?' in ending or '？' in ending:
            continue
        clause = clause.strip().strip('😊🙂🐳🐋✨💙~～').strip()
        if task in ('navigate','inspect','photograph') and not moving and _MOVING_RESULT.search(clause):
            return '지금은 목적지 제안 단계예요. 실제 이동을 시작한 것처럼 말하지 마세요.'
        if not evidence['photo'] and _PHOTO_PROMISE.fullmatch(clause):
            return '이 대화에 저장된 사진이 없습니다. 촬영한 것처럼 안내하기로 약속하지 마세요.'
        if _IMMEDIATE.search(clause) and _CHAT_MOVEMENT.fullmatch(clause):
            return '이 대화 답변만으로 새 주행이나 촬영이 시작되지 않습니다. 확인된 요청 단계에 맞게 다시 답하세요.'
        for kind, pattern in _CLAIMS:
            match = pattern.fullmatch(clause)
            if not match:
                continue
            place = match.groupdict().get('place')
            if place in ('나중','다음','그다음','이후','승인후','허가후','확인후'):
                continue
            if kind == 'arrival' and place and place not in ('여기','거기','그곳','목적지','현장'):
                recorded = str(mission.get('place_name') or '').replace(' ', '')
                if place.replace(' ', '') not in recorded:
                    return '이 대화의 임무 기록에서 해당 장소에 도착한 사실을 확인할 수 없습니다.'
            if kind == 'start':
                return '이 답변으로는 출발하거나 주행을 시작할 수 없습니다. 현재 확인 단계에 맞게 다시 답하세요.'
            new_claim = (_FRESH.search(clause) or
                         (task in _MISSION_TASKS and not _PAST_TIME.search(clause)))
            if not evidence[kind] or (kind != 'moving' and new_claim and
                                      runtime.get('new_observations') is not True):
                return '현재 대화 기록에는 이 실행 주장을 뒷받침하는 근거가 없습니다. 확인된 사실로만 다시 답하세요.'
            break
    return ''
