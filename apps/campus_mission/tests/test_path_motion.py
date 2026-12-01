import math
from campus_mission.path_motion import describe_route

def test_heading_up_can_reverse_down_then_forward_up():
    path=[{'x':0,'y':y,'yaw':math.pi/2} for y in (0,-1,-2,-1,0,1)]
    r=describe_route({'legs':[{'path':path}]})
    assert r['initial_motion']=='reverse' and r['reverse_length_m']==2
    assert [s['direction'] for s in r['legs'][0]['motion_segments']]==['reverse','forward']
    assert r['legs'][0]['motion_segments'][1]['path'][0]['y']==-2

def test_unknown_heading_not_falsely_forward():
    r=describe_route({'legs':[{'path':[{'x':0,'y':0},{'x':1,'y':0}]}]})
    assert r['initial_motion']=='unknown'
