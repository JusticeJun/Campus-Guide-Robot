"""Speed policy cannot be silently reverted by an old map configuration."""

from pathlib import Path

import pytest
import yaml

from rover_navigation.pixhawk_command_adapter_node import bounded_motion
from rover_navigation.speed_policy import AccelerationLimiter, apply_speed_policy


def test_old_map_speed_settings_are_overridden_without_changing_safety_settings():
    config = yaml.safe_load((Path(__file__).parents[1] / 'config/nav2_rtab.yaml').read_text())
    controller = config['controller_server']['ros__parameters']['FollowPath']
    smoother = config['velocity_smoother']['ros__parameters']
    controller['desired_linear_vel'] = 0.5
    controller['regulated_linear_scaling_min_speed'] = 0.4
    controller['min_approach_linear_velocity'] = 0.2
    smoother['max_velocity'][0] = 0.6
    smoother['max_velocity'][2] = 0.36
    smoother['min_velocity'] = [-0.4, 0.0, -0.36]
    smoother['max_accel'][0] = 1.0
    smoother['max_accel'][2] = 0.5
    guard = config['localization_guard']['ros__parameters'].copy()
    apply_speed_policy(config)
    assert controller['desired_linear_vel'] == 0.4
    assert controller['regulated_linear_scaling_min_speed'] == 0.28
    assert controller['regulated_linear_scaling_min_radius'] == 3.0
    assert controller['use_regulated_linear_velocity_scaling']
    assert smoother['max_velocity'] == [0.4, 0.0, 0.288]
    assert smoother['min_velocity'] == [-0.32, 0.0, -0.288]
    assert smoother['feedback'] == 'OPEN_LOOP'
    assert smoother['scale_velocities'] is True
    assert config['localization_guard']['ros__parameters'] == guard
    assert not controller['use_rotate_to_heading']
    assert not controller['allow_reversing']
    assert controller['min_approach_linear_velocity'] == 0.24
    assert smoother['max_accel'] == [0.12, 0.0, 0.4]
    assert smoother['max_decel'][0] == -0.8
    apply_speed_policy(config, 0.35)
    assert controller['regulated_linear_scaling_min_speed'] == 0.35
    smoother['max_velocity'][0] = 0.25
    apply_speed_policy(config)
    assert smoother['max_velocity'][0] == 0.25


@pytest.mark.parametrize('direction', [-1, 1])
def test_acceleration_ramp_preserves_curvature_and_reaches_cruise(direction):
    ramp = AccelerationLimiter()
    results = [ramp.step(direction * .4, direction * .16, i / 10.) for i in range(36)]
    assert results[0] == (0., 0.)
    assert results[10][0] == pytest.approx(direction * .12)
    assert results[30][0] == pytest.approx(direction * .36)
    assert results[-1] == pytest.approx((direction * .4, direction * .16))
    for (v0, _), (v, w) in zip(results, results[1:]):
        assert abs(v - v0) <= .012 + 1e-9
        assert w == pytest.approx(v * .4)


def test_stop_slowdown_reversal_and_scheduler_gap_do_not_bypass_ramp():
    ramp = AccelerationLimiter()
    for i in range(40):
        ramp.step(.5, .2, i / 10.)
    assert ramp.step(.05, .02, 4.) == pytest.approx((.05, .02))
    assert ramp.step(0., .2, 4.01) == (0., 0.)
    assert ramp.step(.5, .2, 40.) == pytest.approx((.012, .0048))
    assert ramp.step(-.4, -.16, 40.1) == (0., 0.)
    assert ramp.step(-.4, -.16, 40.2) == pytest.approx((-.012, -.0048))
    # A clock reversal cannot increase the output magnitude.
    assert ramp.step(-.4, -.16, 39.) == pytest.approx((-.012, -.0048))


@pytest.mark.parametrize('invalid', [0.27, 0.41, float('nan'), float('inf')])
def test_field_comparison_rejects_out_of_range_floor(invalid):
    with pytest.raises(ValueError, match='turn_speed_m_s'):
        apply_speed_policy({}, invalid)


@pytest.mark.parametrize('yaw', [-2.0, 0.0, 2.0])
def test_final_cap_survives_old_override_and_zero_remains_zero(yaw):
    speed, rate = bounded_motion(0.8, yaw, 0.6, 1.7)
    assert speed == 0.4
    assert abs(rate) <= 0.4 / 1.7
    reverse, reverse_rate = bounded_motion(-0.8, yaw, 0.6, 1.7, 0.6)
    assert reverse == -0.32
    assert abs(reverse_rate) <= 0.32 / 1.7
    assert bounded_motion(0.0, yaw, 0.6, 1.7) == (0.0, 0.0)
    assert bounded_motion(0.2, yaw, 0.6, 1.7)[0] == 0.2


def test_reverse_budget_survives_stops_and_allows_forward_escape():
    from rover_navigation.speed_policy import ReverseTravelBudget
    budget = ReverseTravelBudget(2.)
    for i in range(192):
        budget.observe(-i / 100., 0., 0.)
    assert budget.scale(-.3) == 0.
    for _ in range(30):
        budget.observe(-1.91, 0., 0.)
    assert budget.scale(.3) == 1.
    budget.observe(-1.85, 0., 0.)
    assert budget.scale(-.3) == 0.
    budget.observe(-1.58, 0., 0.)
    assert budget.scale(-.3) == 1.
