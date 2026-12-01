"""Describe travel direction separately from vehicle heading, including reversals."""
import math

MAX_APPROACH_REVERSE_M = 2.0


def motion_segments(path):
    segments=[]
    for a,b in zip(path,path[1:]):
        dx,dy=b['x']-a['x'],b['y']-a['y'];length=math.hypot(dx,dy)
        if length<1e-6:continue
        if 'yaw' not in a:direction='unknown'
        else:
            dot=dx*math.cos(a['yaw'])+dy*math.sin(a['yaw'])
            direction='reverse' if dot < 0 else 'forward'
        if not segments or segments[-1]['direction']!=direction:
            segments.append({'direction':direction,'path':[a,b],'length_m':length})
        else:
            segments[-1]['path'].append(b);segments[-1]['length_m']+=length
    return segments


def describe_route(route):
    for leg in route.get('legs',[]):
        leg['motion_segments']=motion_segments(leg['path'])
        leg['reverse_length_m']=sum(s['length_m'] for s in leg['motion_segments'] if s['direction']=='reverse')
    segments=[s for leg in route.get('legs',[]) for s in leg['motion_segments']]
    route['initial_motion']=segments[0]['direction'] if segments else None
    route['reverse_length_m']=sum(s['length_m'] for s in segments if s['direction']=='reverse')
    return route
