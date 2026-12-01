"""Retrieval vocabulary, not a closed list of discoverable objects."""
import re

KINDS = {
    'building': ('건물',), 'entrance': ('출입구', '출입문', '입구', '정문', '후문', '옆문', '측문'),
    'parking': ('주차장', '주차구역'), 'parking_space': ('주차면',),
    'bench': ('벤치', '좌석', '의자'), 'smoking_area': ('흡연구역', '흡연장', '흡연부스'),
    'bicycle_parking': ('자전거주차장', '자전거보관소', '자전거거치대'),
    'vending_machine': ('자판기', '자동판매기'), 'bin': ('쓰레기통', '분리수거함'),
    'sign': ('표지판', '안내판', '표지', '간판'), 'stairs': ('계단',),
    'ramp': ('경사로', '슬로프'), 'walkway': ('통로', '보행로', '인도'),
    'boundary': ('경계', '울타리'), 'barrier': ('차단기', '볼라드'),
    'crosswalk': ('횡단보도',), 'bus_stop': ('버스정류장',),
    'drinking_fountain': ('음수대',), 'toilet': ('화장실',),
    'planter': ('화단',),
    'cafe': ('카페',), 'table': ('테이블', '탁자'), 'shelter': ('정자', '쉼터'),
    'charging_station': ('충전소', '충전기'), 'fire_equipment': ('소화전', '소화기'),
}


def compact(text):
    return re.sub(r'\s+', '', text).casefold()


_BUILDING_CODE = re.compile(r'(?<![a-z0-9])([a-z]+)\s*[-‐‑–]?\s*(\d+)(?![a-z0-9]|\s*[-‐‑–]\s*\d)', re.I | re.ASCII)


def annotate_building_codes(text, labels, *, resolved=None):
    """Resolve building numbers from this map's labels, without using their XY as goals."""
    names = {}
    for label in labels:
        match = _BUILDING_CODE.fullmatch(label.get('code', ''))
        if match and label.get('kind') == 'building':
            names.setdefault((match[1].upper(), match[2]), set()).add(label['name'])

    def annotate(match):
        candidates = names.get((match[1].upper(), match[2]), set())
        if len(candidates) != 1:
            return match[0]
        name = next(iter(candidates))
        if resolved is not None:
            resolved[f'{match[1].upper()}-{match[2]}'] = name
        return f'{match[0]}({name})'

    return _BUILDING_CODE.sub(annotate, text)


def requested_kind(text):
    clean = compact(text)
    matches = [(kind not in ('building','cafe'), len(word), kind) for kind, words in KINDS.items() for word in words if word in clean]
    # A bicycle parking rack must not be mistaken for a car park.
    return max(matches)[2] if matches else None


def named_features(text, features):
    clean = compact(text)
    hits = [(f, compact(a)) for f in features for a in [f.name, *f.aliases] if a and compact(a) in clean]
    # Drop a parent matched only as a substring of its explicitly named child.
    return list({f.id: f for f, a in hits if not any(a != b and a in b for _, b in hits)}.values())


def facility_name_parts(place):
    """Words on the map label that distinguish a facility from its class."""
    generic = {'앞쪽', '뒤쪽', '사이', '인근', '근처', '주변', '구역', '입구', *KINDS.get(place.category, ())}
    return {word for label in (place.name, *place.aliases)
            for word in re.findall(r'[^\W_]+', label.casefold())
            if len(word) >= 2 and word not in generic}


def facility_referents(text, places):
    """Catalog evidence for a single facility reference in the current utterance.

    Comparison, explicitly delegated choices, relative references and compound
    objects need their ordinary dialogue/spatial interpretation. They cannot be
    validated merely by counting matching facility names.
    """
    clean = compact(text)
    if re.search(r'가까운|가까이|가까울|가깝|가장|제일|최근접|최단|아무|어디[든나]|어느곳[이든]|'
                 r'말고|제외|빼고|대신|아니라|각각|모두|전부|[두세네]곳|둘다|양쪽|거기|그곳|그쪽|같은곳|'
                 r'다른|나머지|아까|방금|앞서|(?:그|저|이)(?:주차장|시설|곳)|에서출발', clean):
        return []
    # Keep nested class names (e.g. 자전거주차장) intact. A request that
    # independently names two classes may concern a child or a nearby object.
    words = [(kind, word) for kind, terms in KINDS.items() for word in terms if word in clean]
    kinds = {kind for kind, word in words if not any(word != other and word in other for _, other in words)}
    if len(kinds) != 1:
        return []
    kind = kinds.pop()
    if kind == 'entrance' and entrance_labels(text):
        # A specifically named door can be an operator waypoint whose category
        # is landmark. A nearby parking or plaza entrance is a different door.
        return entrance_targets(text, places) or []
    candidates = [p for p in places if getattr(p, 'category', '') == kind]
    if not candidates:
        return []
    named_places = [p for p in places if getattr(p, 'name', '') and hasattr(p, 'aliases')]
    named = named_features(text, named_places)
    exact = [p for p in named if p.category == kind]
    if exact:
        candidates = exact
    else:
        # A landmark may be written on the lot label without being its DB
        # parent. Match catalogue words, including across punctuation/spacing.
        nearby = [p for p in candidates if any(word in clean for word in facility_name_parts(p))]
        if named and not nearby:
            return []
        candidates = nearby or candidates
    # Cards have five slots. Identical labels alone also cannot distinguish
    # separate candidate numbers in a spoken question.
    names = {compact(p.name) for p in candidates}
    return candidates if len(candidates) <= 5 and len(names) == len(candidates) else []


def entrance_labels(text):
    return {word.replace('측문','옆문') for word in re.findall(r'정문|후문|옆문|측문', compact(text))}


def entrance_area_requested(text):
    """Explicit spatial coverage exceeds a single entrance camera view."""
    scope = compact(text)
    parts = re.split(r'말고|대신(?:에)?|아니라|빼고|제외하고|생략하고',scope)
    if len(parts)>1 and re.search(r'(?:한|1)(?:지점|곳|위치)|(?:여기|이곳|그곳|입구앞)(?:에서)?만',parts[-1]):
        scope = parts[-1]
    return bool(re.search(
        r'반경|둘레|외곽|한바퀴|순회|순찰|샅샅|전역|구석구석|돌아다니|'
        r'여러(?:지점|구간|곳|방향)|양쪽(?:을|에서)?(?:모두|다)|'
        r'(?:주변|근처|인근|일대|구역|공간|정문|후문|입구)(?:을|를|의)?(?:전체|전부|모두|다둘러)|'
        r'(?:주변|근처|인근|일대|구역)(?:을|를)?(?:둘러|돌아|돌며|훑)|'
        r'(?:전체|모든)(?:구간|구역|공간|방향)|[0-9]+(?:[.]\d+)?(?:m|미터)(?:이내|범위|구간)',
        scope,re.I))


def destination_reference(text, places, selected_id):
    # A correction can mention both buildings. Only scope map geometry to the
    # replacement when its name agrees with the model's chosen catalog entry.
    if selected_id:
        for correction in re.finditer(r'말고|대신(?:에)?|아니라', text):
            previous = named_features(text[:correction.start()], places)
            replacement = text[correction.end():]
            named = named_features(replacement, places)
            if previous and all(p.id != selected_id for p in previous) and any(p.id == selected_id for p in named):
                return replacement
    return text


def entrance_targets(text, places):
    """Resolve a specified entrance only from explicit catalogue evidence.

    A building's sole known door is not automatically its main entrance. An
    operator waypoint with a short exact entrance note is also valid evidence;
    arbitrary prose (e.g. 'not the main entrance') is not an alias.
    """
    labels=entrance_labels(text)
    if not labels or requested_kind(text) != 'entrance':return None
    anchors=named_features(text,places)
    if len(labels)!=1 or not anchors or len({compact(p.name) for p in anchors})>1:return []
    label=next(iter(labels));ids={p.id for p in anchors}
    related=[p for p in places if p.id in ids or getattr(p,'parent_id','') in ids]
    result=[]
    for p in related:
        named=any(label in compact(n).replace('측문','옆문') for n in [p.name,*p.aliases])
        noted=(p.id in ids and getattr(p,'source','')=='operator' and
               re.fullmatch(label+r'(?:앞|쪽|입구|출입구)?',compact(getattr(p,'note','')).replace('측문','옆문')))
        if named or noted:result.append(p)
    return result
