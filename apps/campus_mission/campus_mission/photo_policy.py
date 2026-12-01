"""Validate quantities for a photo task already selected by the intent model."""
import re


class PhotoQuantityError(ValueError):
    """A camera plan cannot fulfill the requested number of photos."""


# The manager captures one or two frames per stationary observation, or one per
# moving checkpoint. Other quantities must never silently become the default.
SUPPORTED = (1, 2)
LIMIT = '지금은 사진 수량을 1장이나 2장으로 지정할 수 있어요. 원하는 수량을 다시 알려 주세요.'
UNCLEAR = '촬영할 수량을 하나로 정해 주세요. 여러 지점이라면 전체 수량인지 지점마다 찍을 수량인지 알려 주세요.'
_QUOTES = re.compile(r'''"[^"]*"|'[^']*'|“[^”]*”|‘[^’]*’|「[^」]*」''')
_NATIVE = r'(?:(?:스물|서른|마흔|쉰|예순|일흔|여든|아흔|열)\s*)?(?:한|두|세|석|네|넉|다섯|여섯|일곱|여덟|아홉)|스무|스물|열|서른|마흔|쉰|예순|일흔|여든|아흔'
# A photo noun can itself take a cardinal ("사진 하나", "사진 두 개").
# Normalize this noun phrase only; "건물 하나를 찍어" counts buildings.
_PHOTO_ITEMS = re.compile(r'(?P<noun>(?:사진|셀카)(?:은|는|을|를|도)?\s*(?:딱\s*|총\s*)?)'
                         r'(?:(?P<bare>하나|둘|셋|넷|다섯|여섯|일곱|여덟|아홉|열)(?:\s*개)?'
                         r'|(?P<items>한|두|세|네|\d+)\s*개)(?P<particle>를|는|가|로)?'
                         r'(?=$|[\s.,!?…~·]|[만씩도을은이가]|말고|대신|부탁|찍|촬영)')
_CARDINAL = {'하나':'한', '둘':'두', '셋':'세', '넷':'네'}


def _with_photo_counter(match):
    number = match['bare'] or match['items']
    particle = {'를':'을','는':'은','가':'이','로':'으로'}.get(match['particle'], '')
    return match['noun'] + _CARDINAL.get(number, number) + ' 장' + particle


_AMOUNT = re.compile(r'(?P<number>\d+\s*[~–-]\s*\d+|\d+(?:[.]\d+)?|한두|두세|서너|너덧|' + _NATIVE + r'|[일이삼사오육칠팔구십백천만]+)\s*(?:장|컷)'
                     r'(?=$|[\s.,!?…~·]|[을은이만씩도으로과의]|찍|촬영|말고|부탁|정도|더)')
_CAPTURE_BEFORE = re.compile(r'(?:사진|셀카|촬영|찍을)(?:[은는을의]|\s|딱|총|모두|각각|각|한데|합쳐서|전부|단|최대|최소)*$')
_CAPTURE_AFTER = re.compile(r'^(?:의\s*사진)?(?:씩|만|을|은|으로|이?면|만큼|정도|정도로|으로만|\s)*(?:찍|촬영|부탁|남기|남겨|남길|확보|해\s*줘|바꿔|변경|수정)')
# Inspect also accepts descriptions of existing evidence. Bind its quantity
# only to an explicit new exposure, e.g. "한 장만 새로 찍고 확인해 줘".
_FRESH_AFTER = re.compile(r'^(?:의\s*사진)?(?:씩|만|을|은|으로|새로|다시|직접|\s)*'
                          r'(?:찍(?:은\s*(?:뒤|후|다음)|고|어서|어(?!\s*(?:둔|뒀|놓|놨|준|줬|본))|자|을래|기)'
                          r'|촬영(?:한\s*(?:뒤|후|다음)|하고|해서|해(?:줘|줄|\s|$)|하기|하자))')
_FRESH_BEFORE = re.compile(r'(?:찍을|촬영할)\s*사진(?:은|을|으로)?(?:\s|총|딱)*$')
_PAST = re.compile(r'지난번|저번|어제|지난주|아까|이전|예전|보관한|기존|이미|저장된')
_NEGATIVE = re.compile(r'^(?:씩|만|도|은|을|이|으로|\s)*(?:(?:찍|촬영하)(?:지는?|는\s*건)\s*)?(?:말고|대신|빼고|말아|말자|마(?:[.!?\s]|$)|아니|아닌|않|싫|안\s*(?:찍|촬영))')
_PER_STOP = re.compile(r'각각|각\s*(?:지점|장소)|(?:지점|장소|곳|구간|정차할\s*때)\s*(?:마다|당)')
_TOTAL = re.compile(r'합쳐(?:서)?|통틀어|총(?:량|합|\s*수량)?(?=\s|사진|$)|전체(?:에서|\s*수량)')
_SHORT_AMOUNT = re.compile(r'^(?:아니|이번엔|이번에는|그럼|그러면|그냥|딱|총|각각|사진(?:은|을)?|\s)*$')
_COUNTED_OBJECT = re.compile(r'(?:종이|문서|포스터|전단지|안내판|표지판|티켓|카드)\s*$')


def mentions_planned_images(sentence):
    """Recognize an image count in a proposal, distinct from counted objects in the scene."""
    plain = _PHOTO_ITEMS.sub(_with_photo_counter, _QUOTES.sub(' ', sentence))
    for amount in _AMOUNT.finditer(plain):
        before, after = plain[:amount.start()], plain[amount.end():]
        if (_CAPTURE_BEFORE.search(before)
                or re.search(r'(?:이미지|프레임)(?:를|을|는|은)?\s*$', before)
                or re.match(r'^\s*(?:의\s*)?(?:사진|이미지|프레임)', after)):
            return True
        if not _COUNTED_OBJECT.search(before) and re.match(
                r'^(?:씩|만|을|으로|\s)*(?:찍|촬영|분석|판독|첨부)', after):
            return True
    return False


def requested_quantity(task, text):
    """Read affirmative photo amounts only after intent classification."""
    if task not in ('photograph', 'inspect'):
        return None
    quantities = {}
    rejected = False
    plain = _PHOTO_ITEMS.sub(_with_photo_counter, _QUOTES.sub(' ', text or ''))
    previous_end = 0
    for match in _AMOUNT.finditer(plain):
        before = plain[previous_end:match.start()]
        after = plain[match.end():]
        previous_end = match.end()
        clause = re.split(r'[,.!?;\n]|말고|아니고|대신(?:에)?', before)[-1]
        if task == 'inspect':
            if not (_FRESH_AFTER.match(after) or _FRESH_BEFORE.search(clause)):
                continue
            if _PAST.search(clause) and not re.search(r'새로|지금|이번|다시|가서|도착', clause+after[:12]):
                continue
        # The counter is also used for paper, tickets and posters. A count of
        # photographed objects is independent of the number of exposures.
        if _COUNTED_OBJECT.search(clause):
            continue
        if not (_CAPTURE_BEFORE.search(clause) or _CAPTURE_AFTER.match(after)
                or _SHORT_AMOUNT.fullmatch(clause) or _PER_STOP.search(clause)
                or _TOTAL.search(clause) or _FRESH_AFTER.match(after) or _FRESH_BEFORE.search(clause)
                or re.search(r'(?:에서|거기서)\s*$', clause)):
            continue
        word = match['number'].replace(' ', '')
        if word.isdecimal():
            value = int(word)
        else:
            value = {'한': 1, '일': 1, '두': 2, '이': 2}.get(word, 0)
        if _NEGATIVE.match(after):
            rejected = True
            continue
        if word in ('한두','두세','서너','너덧') or re.search(r'[~–-]', word):
            raise PhotoQuantityError(UNCLEAR)
        per_stop = bool(re.match(r'^\s*씩', after) or _PER_STOP.search(clause))
        if per_stop and _TOTAL.search(clause):
            raise PhotoQuantityError(UNCLEAR)
        scope = 'per_stop' if per_stop else 'total'
        if value not in SUPPORTED:
            raise PhotoQuantityError(LIMIT)
        if scope in quantities and quantities[scope] != value:
            raise PhotoQuantityError(UNCLEAR)
        quantities[scope] = value
    if not quantities:
        if rejected:
            raise PhotoQuantityError(UNCLEAR)
        return None
    if len(quantities) == 2:
        return {'count': quantities['per_stop'], 'scope': 'per_stop', 'total': quantities['total']}
    scope, count = quantities.popitem()
    return {'count': count, 'scope': scope}


def captures_per_stop(quantity, plan):
    moving = bool(plan and plan.get('capture_mode') == 'on_route')
    if quantity is None:
        return 1 if moving else 2
    if not isinstance(quantity, dict) or quantity.get('scope') not in ('total', 'per_stop'):
        raise PhotoQuantityError(UNCLEAR)
    count = quantity.get('count')
    if type(count) is not int or count not in SUPPORTED:
        raise PhotoQuantityError(LIMIT)
    stops = sum(s.get('role') != 'exit' for s in plan['stops']) if plan else 1
    if stops < 1:
        raise PhotoQuantityError('이 계획에는 촬영 지점이 없어요. 촬영할 위치를 지정해 주세요.')
    if quantity['scope'] == 'total':
        if count % stops:
            raise PhotoQuantityError(f'총 {count}장 요청을 촬영 지점 {stops}곳에 맞출 수 없어요. '
                                     '지점을 줄이거나 지점마다 찍을 수량을 알려 주세요.')
        count //= stops
    if 'total' in quantity and (type(quantity['total']) is not int or quantity['total'] not in SUPPORTED
                                or quantity['total'] != count * stops):
        raise PhotoQuantityError('지점마다 찍을 수량과 요청한 전체 수량이 지도에 표시된 촬영 지점 수와 맞지 않아요.')
    if moving and count != 1:
        raise PhotoQuantityError('이동 중에는 표시된 촬영 지점마다 한 장씩 찍을 수 있어요. 수량이나 촬영 위치를 변경해 주세요.')
    return count


def reviewed_count(task, plan, text=''):
    """Recheck the stored per-stop count before preparation and mission creation."""
    if task not in ('photograph', 'inspect'):
        return 0
    current = requested_quantity(task, text)
    quantity = (plan or {}).get('photo_quantity', current)
    if current and current != quantity:
        raise PhotoQuantityError('허가 화면의 사진 수량이 요청과 달라요. 촬영 계획을 다시 확인해 주세요.')
    count = captures_per_stop(quantity, plan)
    stored = (plan or {}).get('photo_count', count)
    # Old moving plans stored the stationary default of two, despite taking
    # one frame per checkpoint. They need a fresh review with accurate facts.
    if type(stored) is not int or stored not in SUPPORTED or stored != count:
        raise PhotoQuantityError('허가 화면의 사진 수량이 요청과 달라요. 촬영 계획을 다시 확인해 주세요.')
    return count
