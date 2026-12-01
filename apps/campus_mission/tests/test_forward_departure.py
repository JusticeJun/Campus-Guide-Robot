import math
import pytest
import asyncio
from types import SimpleNamespace
from unittest.mock import AsyncMock

from campus_mission.parking_policy import retain_transit_poses, validate_aisle_leg


def test_survey_preview_preserves_reverse_start_and_execution_checks_distance():
    path = [{'x':-float(i), 'y':0., 'yaw':0.} for i in range(42)]
    plan = {'capture_track':{'length_m':3.}, 'stops':[{'pose':path[-1]}]}
    route = {'status':'planned', 'legs':[{'path':path, 'length_m':41.}]}
    retain_transit_poses(plan, route, plan['stops'])
    assert [p['x'] for p in plan['transit_poses']['approach']] == [-14., -28.]
    assert route['legs'][0]['path'] == path[:15]
    plan['forward_departure_legs'] = 1
    with pytest.raises(ValueError, match='후진'):
        validate_aisle_leg(plan, 0, route['legs'][0]['path'])


@pytest.mark.parametrize('xs, accepted', [
    ([0., -2., 1.], True), ([0., -2.01, 1.], False),
    ([0., -.8, .2, -1.1], False), ([0., 1.], True),
])
def test_live_departure_reverse_distance(xs, accepted):
    from campus_mission.parking_policy import valid_departure_motion
    path = [{'x':x, 'y':0., 'yaw':0.} for x in xs]
    assert valid_departure_motion(path) is accepted


@pytest.mark.parametrize('clear_connection', [True, False])
def test_long_reverse_can_be_replaced_by_checked_forward_turn(monkeypatch, clear_connection):
    from campus_mission.plan_preview import bounded_survey_approach
    from campus_mission import view_selection
    monkeypatch.setattr(view_selection, 'sensor_facts', lambda _: {'turn_radius_m': 2.})
    origin = {'x':0., 'y':0., 'yaw':0.}
    join = {'x':-12., 'y':0., 'yaw':3.14}
    result = {'start':origin, 'plan':{'transit_poses':{'approach':[join]}},
              'route':{'legs':[{'path':[origin,join]}]}}
    async def plan(_operation, *, start, pose, **_kwargs):
        if start == origin and pose == join:
            return [origin,join]
        if start == origin:
            return [origin,pose]
        if not clear_connection:
            return []
        mid = {'x':start['x']+.1*math.cos(start['yaw']), 'y':start['y']+.1*math.sin(start['yaw'])}
        mid['yaw'] = math.atan2(pose['y']-mid['y'], pose['x']-mid['x'])
        return [start,mid,pose]
    manager = SimpleNamespace(bridge=SimpleNamespace(call=AsyncMock(side_effect=plan)), catalog=None, history=lambda: [])
    if clear_connection:
        asyncio.run(bounded_survey_approach(manager,result))
        assert result['plan']['forward_departure_legs'] == 2
        assert result['plan']['transit_poses']['approach'][-1] == join
        assert result['route']['legs'][0]['path'][-1] == result['route']['legs'][1]['path'][0]
    else:
        with pytest.raises(ValueError,match='연결'):
            asyncio.run(bounded_survey_approach(manager,result))
        assert result['plan']['transit_poses']['approach'] == [join]


def test_reverse_pivot_remains_in_route_until_reached(monkeypatch):
    from campus_mission import view_selection
    from campus_mission.plan_preview import bounded_survey_approach
    monkeypatch.setattr(view_selection, 'sensor_facts', lambda _: {'turn_radius_m': 2.})
    origin = {'x':0., 'y':0., 'yaw':0.}
    join = {'x':-16., 'y':-2., 'yaw':3.14}
    result = {'start':origin, 'plan':{'transit_poses':{'approach':[join]}},
              'route':{'legs':[{'path':[origin,join]}]}}
    async def plan(_operation, *, start, pose, **_kwargs):
        if start == origin and pose['x'] > 1.:
            return []
        if start['x'] > 1.:
            return [dict(start, yaw=3.14),pose]
        return [start,pose]
    manager = SimpleNamespace(bridge=SimpleNamespace(call=AsyncMock(side_effect=plan)), catalog=None, history=lambda: [])
    asyncio.run(bounded_survey_approach(manager,result))
    plan = result['plan']
    assert plan['precise_transit'] and plan['forward_departure_legs'] == 3
    assert plan['transit_poses']['approach'][0]['x'] == -1.3
    assert [leg['path'][-1] for leg in result['route']['legs']] == plan['transit_poses']['approach']


@pytest.mark.parametrize('x,y,yaw,first_x', [
    (3., 0., 0., 4.), (3., 0., math.pi, 0.), (3., 1.5, 0., 0.), (-2., 0., 0., 0.),
])
def test_optional_aisle_extension_only_starts_ahead_when_already_entering(x, y, yaw, first_x):
    from campus_mission.parking_policy import plan_aisle_survey
    stops = [{'pose':{'x':s, 'y':0., 'yaw':0.}, 'sample_ids':[i]} for i, s in enumerate((10., 15.))]
    plan = {'target_id':'lot', 'travel_style':'straight_aisle', 'stops':stops}
    zone = {'id':'lot', 'points':[(0.,-2.),(22.,-2.),(22.,2.),(0.,2.)]}
    plan_aisle_survey(SimpleNamespace(free=lambda *_:True), plan, [zone], {'x':x, 'y':y, 'yaw':yaw})
    assert stops[0]['pose']['x'] == first_x
    assert [s['pose']['x'] for s in stops if s['sample_ids']] == [10., 15.]
    assert stops[-1]['pose']['x'] == 22.
