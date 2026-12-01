import math

import pytest

from campus_mission.tracking_display import tracking_display


def sample():
    return {'path': [{'x': 22., 'y': -13., 'yaw': -.7},
                     {'x': 23., 'y': -14., 'yaw': -.7}],
            'goal_id': 'goal-1', 'session_id': 'session-1',
            'stamp_ns': 100_000_000_000, 'received_at': 10.}


def display(value, **overrides):
    return tracking_display(value, **dict(owner='goal-1', session='session-1',
        ros_now_ns=100_500_000_000, now=10.5, goal_started_ns=99_000_000_000, **overrides))


def test_controller_path_has_its_own_freshness_and_does_not_change_input():
    value = sample()
    result = display(value)
    assert result['tracking_path'] == value['path']
    assert result['tracking_path_goal_id'] == 'goal-1'
    assert result['tracking_path_age'] == .5
    assert value['stamp_ns'] == 100_000_000_000


@pytest.mark.parametrize('patch', [
    {'goal_id': 'previous-goal'}, {'session_id': 'previous-navigation'},
    {'stamp_ns': 98_000_000_000}, {'stamp_ns': 101_000_000_000},
    {'received_at': 8.}, {'path': []},
    {'path': [{'x': math.nan, 'y': 0., 'yaw': 0.}]},
])
def test_old_goal_session_acquisition_or_invalid_path_cannot_be_displayed(patch):
    assert display({**sample(), **patch})['tracking_path'] == []


def test_republishing_old_acquisition_does_not_refresh_it():
    value = {**sample(), 'received_at': 20.}
    result = tracking_display(value, owner='goal-1', session='session-1',
        ros_now_ns=110_000_000_000, now=20.)
    assert result['tracking_path'] == []
    assert tracking_display(sample(), owner=None, session='session-1',
        ros_now_ns=100_500_000_000, now=10.5)['tracking_path'] == []
