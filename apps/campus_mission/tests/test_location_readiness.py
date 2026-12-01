import math

import pytest

from campus_mission.location_readiness import (
    display_state, localization_pose_reason, location_ready, position_known,
)


def state():
    return {'connected': True, 'ready': True, 'map_match': True, 'pose_valid': True,
            'pose': {'x': 22., 'y': -13., 'yaw': -.7}, 'path': [{'x': 0., 'y': 0., 'yaw': 0.}],
            'status_monotonic': 100., 'external_navigation': {}}


def test_current_position_survives_disarm_pause_and_completion_without_motion_permission():
    s = state()
    for reason in ('manual_mode', 'stopped_obstacle', 'motion_paused', 'goal_succeeded'):
        s.update(ready=False, reason=reason, fcu={'armed': False, 'mode': 'MANUAL'})
        assert position_known(s, now=101.)
        assert display_state(s, now=101.)['pose'] == s['pose']
        assert not location_ready(s)


def test_stalled_telemetry_does_not_present_old_camera_or_fcu_state():
    s = {**state(), 'stationary':True, 'camera_age':.1, 'fcu':{'connected':True,'armed':True},
         'external_navigation':{'fresh':True}, 'navigation':'executing', 'external_goal':True}
    snapshot = display_state(s, now=105)
    assert not snapshot['telemetry_fresh'] and not snapshot['ready']
    assert snapshot['stationary'] is snapshot['camera_age'] is snapshot['fcu'] is None
    assert snapshot['navigation']=='unknown' and snapshot['external_goal'] is None
    assert s['stationary'] and s['fcu']['armed']


@pytest.mark.parametrize('change', [
    {'pose_valid': False}, {'connected': False}, {'map_match': False},
    {'pose': {'x': math.nan, 'y': 0., 'yaw': 0.}},
    {'pose': {'x': 0., 'y': math.inf, 'yaw': 0.}},
    {'pose': {'x': 0., 'y': 0.}}, {'status_monotonic': 90.},
    {'status_monotonic': 110.}, {'status_monotonic': math.nan},
])
def test_invalid_position_cannot_escape_in_api_as_origin_or_live_path(change):
    s = state(); s.update(tracking_path=s['path'],tracking_path_goal_id='goal-1'); s.update(change)
    out = display_state(s, now=101.)
    assert out['pose'] is None and out['path'] == [] and not out['pose_valid']
    assert out['tracking_path'] == [] and out['tracking_path_goal_id'] is None
    assert s.get('path')  # Presentation never rewrites the bridge's telemetry.


def test_intermittent_matching_uses_current_odometry_without_requiring_new_registration():
    args = dict(pose_age=.04, odom_age=.04, odom_received_age=.02,
                localization={'session_id': 'navigation-2', 'position_valid': True,
                              'last_registration_age_s': 95.},
                localization_age=.1, localization_stamp_age=.15)
    assert localization_pose_reason(state()['pose'], **args) == ''
    # Re-broadcast TF or a just-received retained state cannot revive old sensors.
    for key, value in (('odom_age', 2.), ('odom_received_age', 2.),
                       ('localization_stamp_age', 12.), ('localization_stamp_age', -.5),
                       ('pose_age', math.nan)):
        changed = {**args, key: value}
        assert localization_pose_reason(state()['pose'], **changed)
    args['localization'] = {'session_id': 'new-navigation', 'position_valid': False,
                            'position_reason': 'waiting_native_localization'}
    assert localization_pose_reason(state()['pose'], **args) == 'waiting_native_localization'


def test_explicit_unverified_pose_blocks_planning_even_if_ready_flag_lags():
    s = state(); s.pop('status_monotonic'); s['pose_valid'] = False
    assert not location_ready(s)
