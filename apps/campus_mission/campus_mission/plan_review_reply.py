"""Choose the response displayed alongside a new or revised destination card."""
import math


def same_viewpoints(previous, current):
    if len(previous) != len(current):
        return False
    for old, new in zip(previous, current):
        a, b = old['pose'], new['pose']
        distance = math.hypot(a['x'] - b['x'], a['y'] - b['y'])
        angle = a['yaw'] - b['yaw']
        yaw_error = abs(math.atan2(math.sin(angle), math.cos(angle)))
        if not (distance < .05 and yaw_error < .02):
            return False
    return True


def review_reply(plan, decision, previous, refinement, comparison, model_reply):
    target = plan['target_name']
    if comparison:
        return (f"요청한 시설 중 로버에서 직선으로 약 {comparison['distance_m']:.1f} m 떨어진 "
                f"{comparison['name']} 표시점이 가장 가까워요. 이곳으로 경로를 계산할까요?", False)
    if plan.get('views_pending_location'):
        return (f"{target} 위치를 지도에 표시했어요. 아직 이동·촬영하지 않았어요. "
                "이곳이 맞나요? 현재 위치가 확인되면 촬영 지점과 경로를 표시할게요.", False)
    observation_count = sum(stop.get('role') != 'exit' for stop in plan['stops'])
    if plan.get('observation_task', {}).get('relation') in ('model_point', 'model_area'):
        scope = ''
        if plan['unobserved_sample_ids']:
            covered = len(plan['samples']) - len(plan['unobserved_sample_ids'])
            scope = f" 지도 표본 {len(plan['samples'])}곳 중 {covered}곳이 예상 시야에 들어와요."
        return (f"{target}을 살펴볼 촬영 위치 {observation_count}곳을 지도에 표시했어요."
                f"{scope} 이 위치로 경로를 계산할까요?", False)
    if plan.get('view_selection'):
        return plan['view_selection'].get('reply', ''), True
    if decision.get('_review_card_only'):
        return '', False
    if model_reply is not None:
        return decision['reply'], True
    activity = {'navigate': '이동할', 'photograph': '촬영할', 'inspect': '살펴볼'}[decision['task']]
    reply = (f"{target}에서 {activity} 지점 {observation_count}개를 지도에 표시했어요. "
             "이 목적지가 맞을까요? 확인해 주시면 경로를 계산한 뒤 주행 허가를 받을게요. ")
    if (decision['task'] == 'photograph' and plan.get('photo_count') == 1
            and observation_count == 1 and plan.get('capture_mode') != 'on_route'):
        reply += '도착 후 사진은 요청하신 한 장만 촬영할게요. '
    if refinement and not decision.get('execution_adjustment'):
        same = same_viewpoints(previous['stops'], plan['stops'])
        framing = ('대상 중앙이 화면 가운데에 오도록 다시 계산했어요. '
                   if plan.get('observation_task', {}).get('frontal_view') else '요청하신 구도로 다시 계산했어요. ')
        position = '기존 위치가 조건에 맞아 좌표는 그대로예요. ' if same else '수정한 관찰 위치와 방향을 지도에 표시했어요. '
        reply = framing + position + reply
    if plan.get('departure'):
        reply+=('주차열을 따라 이동하면서 사진을 찍고, 마지막에 표시한 주차장 밖 지점으로 나온 뒤 분석할게요. '
                if decision['task']=='inspect' else '주차열을 따라 이동하면서 사진을 찍고, 마지막에 표시한 주차장 밖 지점으로 나올게요. ')
    reply+='원하시면 지도에서 살펴볼 대상을 직접 표시해 주셔도 돼요. 아직 이동·촬영하지 않았어요.'
    if plan.get('observation_task',{}).get('coverage_scope')=='verified_sections_only':
        reply+=' 주차장 전체가 아니라 위치가 확인된 주차열 구간을 나눠 살펴보는 계획이에요. 다른 구간의 빈자리는 알 수 없어요.'
    if plan.get('observation_task',{}).get('coverage_scope')=='observed_surface_only':
        reply+=' 위치가 확인된 전면에서 살펴보는 계획이에요. 가려진 내부나 반대편까지 확인할 수 있는 건 아니에요.'
    return reply, False
