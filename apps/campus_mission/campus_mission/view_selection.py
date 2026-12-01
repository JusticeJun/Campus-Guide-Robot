"""Bind a model's inspection proposal to calibrated, map-validated camera poses."""
import json
import math
import re
from pathlib import Path

import yaml

# Resource budget per moving inspection. One VLM call already in progress
# may finish after the soft deadline. A missed bay never establishes a full lot.
MAX_CAPTURE_FRAMES = 12
MAX_REVIEW_FRAMES = 4
REVIEW_SECONDS = 90.


from .reply_evidence import reply_issue, requests_destination_review


def sensor_facts(catalog):
    config = Path(__file__).resolve().parents[3] / 'rover_navigation/config/nav2_rtab.yaml'
    nav = yaml.safe_load(config.read_text())
    footprint = yaml.safe_load(nav['global_costmap']['global_costmap']['ros__parameters']['footprint'])
    xs, ys = zip(*footprint)
    with catalog.semantic.connect() as db:
        row = db.execute("SELECT value FROM metadata WHERE key='camera_model'").fetchone()
    if not row:
        raise ValueError('현재 지도에 등록된 카메라 보정값을 찾지 못했어요.')
    camera = json.loads(row[0])
    mount = camera['camera_to_base']
    fov = math.atan2(camera['cx'],camera['fx']) + math.atan2(camera['width']-camera['cx'],camera['fx'])
    return {'length_m':round(max(xs)-min(xs),3), 'width_m':round(max(ys)-min(ys),3),
            'turn_radius_m':nav['planner_server']['ros__parameters']['GridBased']['minimum_turning_radius'],
            'nominal_speed_m_s':nav['controller_server']['ros__parameters']['FollowPath']['desired_linear_vel'],
            'camera_width_px':camera['width'], 'horizontal_fov_deg':round(math.degrees(fov),1),
            'camera_yaw_deg':round(math.degrees(math.atan2(mount[1][2],mount[0][2])),1)}


async def select_views(ai, catalog, plan, question, *, live_origin=False):
    survey = plan.get('capture_track')
    choices = plan.pop('view_options', [])
    if not survey and not choices:
        return
    rig = sensor_facts(catalog)
    task = plan['observation_task']
    near, far = task['minimum_camera_distance_m'], task['max_camera_distance_m']
    facts = {'request':question,'target':plan['target_name'],'rover':rig,
             'view_range_m':[near,far], 'objective':task['objective']}
    if survey:
        stops = [s for s in plan['stops'] if s.get('role') != 'exit']
        segments = [math.dist((a['pose']['x'],a['pose']['y']), (b['pose']['x'],b['pose']['y']))
                    for a,b in zip(stops,stops[1:])]
        # Bound the gap by optical working depth and usable horizontal span.
        # These are design limits, not a claim of seeing every bay.
        span = 2*((near+far)/2)*math.tan(math.radians(rig['horizontal_fov_deg']/2))
        overlap_gap = min(far-near,span)*.75
        maximum = max(overlap_gap,min(max(segments),4*overlap_gap))
        minimum = math.ceil(max(rig['length_m'], rig['nominal_speed_m_s']*1.5)*2)/2
        # Enforce the capture budget before the model chooses, for any mix
        # of the offered gaps. Keep every measured waypoint as an endpoint.
        def frame_count(gap):
            return 1+sum(max(1,math.ceil(s/gap-1e-8)) for s in segments)
        if len(segments)+1>MAX_CAPTURE_FRAMES:
            raise ValueError('관찰할 필수 지점이 촬영 예산보다 많아요. 확인할 구간을 좁혀 주세요.')
        while frame_count(minimum)>MAX_CAPTURE_FRAMES:
            minimum += .5
        maximum = max(minimum,maximum)
        spacings = [i/2 for i in range(round(2*minimum),math.floor(2*maximum)+1)]
        if not spacings:
            raise ValueError('차체와 카메라 조건에 맞는 이동 촬영 간격을 확보할 수 없어요.')
        facts.update(track_length_m=round(sum(segments),2), segment_lengths_m=[round(v,2) for v in segments],
                     track_waypoints=[s['pose'] for s in stops], measured_samples=plan['samples'],
                     spacing_options_m=spacings, overlapping_view_gap_m=round(overlap_gap,1),
                     example_frame_counts={str(g):1+sum(math.ceil(s/g) for s in segments) for g in spacings[::4]},
                     max_capture_frames=MAX_CAPTURE_FRAMES,
                     review_zones=min(MAX_REVIEW_FRAMES, math.ceil(sum(segments)/max(far,2*overlap_gap))),
                     max_vlm_frames=MAX_REVIEW_FRAMES, additional_review_budget_s=REVIEW_SECONDS,
                     analysis_after_exit=bool(plan.get('departure')))
        choice = {'type':'array','minItems':len(segments),'maxItems':len(segments),
                  'items':{'type':'number','enum':spacings}}
    else:
        facts['views'] = [{'id':i+1, **s} for i,s in enumerate(choices)]
        choice = {'type':'array','minItems':1,'maxItems':len(choices),
                  'items':{'type':'integer','enum':list(range(1,len(choices)+1))}}
    # The managed local model stops the whole navigation stack to free GPU
    # memory. Once localized, finish this geometry-only step on the CPU.
    preserve_pose = live_origin and getattr(ai, 'resources', None) is not None and getattr(ai, 'provider', None) == 'ollama'
    if preserve_pose:
        selected = [1]  # The planner's top validated full-coverage stationary view.
        if survey:
            gap = max((g for g in spacings if g <= overlap_gap), default=spacings[0])
            selected = [gap] * len(segments)
            zones = facts['review_zones']
            # Prefer a measured camera waypoint within each review zone.
            along = 0.
            measured = []
            for index, stop in enumerate(stops):
                if index:
                    along += segments[index-1]
                if stop.get('sample_ids'):
                    measured.append(round(100*along/sum(segments)))
            priorities = []
            for zone in range(zones):
                middle = (zone+.5)*100/zones
                options = [p for p in measured if min(zones-1,p*zones//100)==zone]
                priorities.append(min(options,key=lambda p:abs(p-middle)) if options else round(middle))
    else:
        for attempt in range(2):
            response = await ai.choose_inspection_views(facts, choice)
            selected = response.get('selection')
            if not isinstance(selected,list):
                valid = False
            elif survey:
                valid = len(selected)==len(segments) and all(type(v) in (int,float) and v in spacings for v in selected)
            else:
                valid = (1<=len(selected)<=len(choices) and all(type(v) is int and 1<=v<=len(choices) for v in selected)
                         and len(set(selected))==len(selected))
            priorities = response.get('review_percentages')
            if survey:
                valid = (valid and isinstance(priorities,list) and 1<=len(priorities)<=MAX_REVIEW_FRAMES and
                         all(type(v) is int and 0<=v<=100 for v in priorities) and len(set(priorities))==len(priorities))
            if valid:
                break
            if attempt:
                raise ValueError('촬영 위치 선택이 현재 지도 후보와 일치하지 않아요.')
            facts['correction'] = ('구간 수와 같은 개수의 간격을 순서대로 써 주세요.' if survey else
                                   '서로 다른 후보 번호만 선택해 주세요.')
    if survey:
        frames = [stops[0]]
        for a,b,length,gap in zip(stops,stops[1:],segments,selected):
            intervals = max(1, math.ceil(length/gap-1e-8))
            start, end = a['pose'], b['pose']
            for i in range(1, intervals):
                pose = {k:start[k]+(end[k]-start[k])*i/intervals for k in ('x','y')}
                frames.append({'pose':{**pose,'yaw':start['yaw']}, 'sample_ids':[]})
            frames.append(b)
        for i, frame in enumerate(frames):
            neighbors = frames[max(0,i-1):i] + frames[i+1:i+2]
            gap = min(math.hypot(frame['pose']['x']-n['pose']['x'],frame['pose']['y']-n['pose']['y']) for n in neighbors)
            frame['capture_radius_m'] = min(.9, gap*.45)
        survey.update(frames=frames,segment_spacing_m=selected,review_percentages=priorities,
                      review_seconds=REVIEW_SECONDS)
    else:
        plan['stops'][:1] = [choices[i-1] for i in selected]
    if preserve_pose:
        plan['view_selection'] = {'method':'map_camera_geometry','vehicle_camera':rig}
        return
    plan['view_selection'] = {'model':ai.llm, 'vehicle_camera':rig}
    if response.get('image_detail') in ('overview','fine_detail'):
        plan['image_detail'] = response['image_detail']
    reply = response.get('reply')
    reply = review_question(reply)
    if not reply:
        facts = {'지도에 제안한 목적지':plan['target_name'],'단계':'출발 전, 사용자가 지도 위치를 확인하는 중'}
        try:
            answer = await ai._answer_from_facts(question,[],facts,
                '사용자에게 지도에 제안한 위치가 원하는 곳인지 묻는 짧은 질문 한 문장만 쓰세요.')
            reply = review_question(answer)
        except (ValueError,RuntimeError,TimeoutError):
            reply = ''
    if reply:
        plan['view_selection']['reply'] = reply


def review_question(text):
    if not isinstance(text,str):
        return ''
    def valid(value):
        return (len(value)<=160 and requests_destination_review(value) and not reply_issue(value,'inspect',{})
                and not re.search(r'[*#%]|백경이로서|(?:도착|방문|촬영)(?:했으니|했기에|했는데|한 상태|했어요|했습니다)|'
                                  r'(?:현재|지금).{0,22}(?:하고 있|중이에)|(?:이제|바로)\s*(?:가|출발)|'
                                  r'(?:번호|위치|시선)\s*\d|\(\d+\)|\d\s*[,，]|\d\s*(?:번|m|미터)',value))
    if valid(text):
        return text.strip()
    # If a separate technical preamble is unsuitable, retain the model's
    # own complete confirmation question, including any named destination.
    for sentence in reversed(re.findall(r'[^.!?。！？,，\n]+[.!?。！？]*',text)):
        if valid(sentence.strip()) and not re.search(r'도착했|촬영했|출발했',text):
            return sentence.strip()
    return ''
