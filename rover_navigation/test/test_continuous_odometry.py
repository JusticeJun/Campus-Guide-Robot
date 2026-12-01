"""Continuous control-frame pose from measured, filtered body motion."""

from copy import deepcopy
import math

from nav_msgs.msg import Odometry
import pytest

from rover_navigation.continuous_odometry import ContinuousOdometry


def observation(t, vx=0.0, vy=0.0, wz=0.0, raw_x=0.0, raw_y=0.0, raw_yaw=0.0):
    msg = Odometry()
    stamp = round(t * 1e9)
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 10**9)
    msg.header.frame_id, msg.child_frame_id = 'odom', 'base_link'
    msg.pose.pose.position.x, msg.pose.pose.position.y = raw_x, raw_y
    msg.pose.pose.orientation.z = math.sin(raw_yaw / 2)
    msg.pose.pose.orientation.w = math.cos(raw_yaw / 2)
    msg.twist.twist.linear.x, msg.twist.twist.linear.y = vx, vy
    msg.twist.twist.angular.z = wz
    for i, variance in ((0, .01), (7, .02), (35, .03)):
        msg.pose.covariance[i] = variance
        msg.twist.covariance[i] = variance
    msg.pose.covariance[1] = msg.pose.covariance[6] = .002
    return msg


def yaw(msg):
    q = msg.pose.pose.orientation
    return math.atan2(2*q.w*q.z, 1-2*q.z*q.z)


def test_visual_heading_correction_does_not_invent_measured_angular_velocity():
    c = ContinuousOdometry()
    c.update(observation(1.))
    c.update(observation(1.05))
    assert c.heading_reference.observe(1.025, 0., 0., .1)
    output = c.update(observation(1.10))
    assert 0. < yaw(output) <= .001500001
    assert output.twist.twist.angular.z == 0.


def test_origin_and_raw_observation_are_preserved_without_importing_absolute_pose():
    integrator = ContinuousOdometry()
    raw = observation(10, vx=.3, raw_x=120., raw_y=-30., raw_yaw=2.)
    saved = deepcopy(raw)
    output = integrator.update(raw)
    assert output.pose.pose.position.x == output.pose.pose.position.y == 0.
    assert yaw(output) == 0.
    assert output.header == raw.header and output.child_frame_id == raw.child_frame_id
    assert output.twist == raw.twist
    assert list(output.pose.covariance) == list(raw.pose.covariance)
    assert raw == saved


def test_mutating_old_input_or_output_cannot_change_next_motion_step():
    integrator, reference = ContinuousOdometry(), ContinuousOdometry()
    raw = observation(10., vx=.4, wz=.1)
    output = integrator.update(raw)
    reference.update(deepcopy(raw))
    output.header.stamp.sec = 55
    output.twist.twist.linear.y = -.25
    output.twist.covariance[7] = 99.
    assert raw.header.stamp.sec == 10
    assert raw.twist.twist.linear.y == 0. and raw.twist.covariance[7] == .02
    raw.header.stamp.sec = 0
    raw.twist.twist.linear.x = 99.
    raw.twist.covariance[0] = 999.
    output.twist.twist.angular.z = 99.
    next_input = observation(10.1, vx=.4, wz=.1)
    assert integrator.update(next_input) == reference.update(next_input)


@pytest.mark.parametrize('velocity', [.4, -.4])
def test_signed_straight_motion_ignores_large_filter_position_and_yaw_corrections(velocity):
    integrator = ContinuousOdometry()
    integrator.update(observation(10, vx=velocity))
    for index in range(1, 21):
        output = integrator.update(observation(10+index*.1, vx=velocity,
                                               raw_x=100.*(-1)**index, raw_y=50., raw_yaw=2.5))
    assert output.pose.pose.position.x == pytest.approx(2*velocity)
    assert output.pose.pose.position.y == pytest.approx(0.)
    assert yaw(output) == pytest.approx(0.)


@pytest.mark.parametrize('velocity,rate', [(.4, .3), (-.4, .3), (.4, -.3), (-.4, -.3)])
def test_curves_follow_se2_motion_in_both_gears(velocity, rate):
    integrator = ContinuousOdometry()
    integrator.update(observation(10, vx=velocity, wz=rate))
    for index in range(1, 21):
        output = integrator.update(observation(10+index*.1, vx=velocity, wz=rate))
    assert output.pose.pose.position.x == pytest.approx(velocity/rate*math.sin(rate*2))
    assert output.pose.pose.position.y == pytest.approx(velocity/rate*(1-math.cos(rate*2)))
    assert yaw(output) == pytest.approx(rate*2)


def test_acceleration_uses_both_endpoints_and_stopped_twist_cannot_move_pose():
    integrator = ContinuousOdometry()
    integrator.update(observation(10))
    accelerated = integrator.update(observation(10.1, vx=.4))
    assert accelerated.pose.pose.position.x == pytest.approx(.02)
    stopped = integrator.update(observation(10.2))
    assert stopped.pose.pose.position.x == pytest.approx(.04)
    still = integrator.update(observation(10.3, raw_x=9., raw_yaw=2.))
    assert still.pose.pose == stopped.pose.pose


@pytest.mark.parametrize('explicit,duration', [(True, .1), (False, .6), (True, 2.)])
def test_gap_preserves_pose_and_accounts_for_unobserved_motion(explicit, duration):
    integrator = ContinuousOdometry()
    first = integrator.update(observation(10, vx=.4, wz=.3))
    if explicit:
        integrator.mark_gap()
    resumed = integrator.update(observation(10+duration, vx=-.2, raw_x=50., raw_yaw=2.))
    assert resumed.pose.pose == first.pose.pose
    assert resumed.pose.covariance[0] >= first.pose.covariance[0] + (.5*duration)**2
    assert resumed.pose.covariance[7] >= first.pose.covariance[7] + (.5*duration)**2
    assert resumed.pose.covariance[35] >= first.pose.covariance[35] + (.36*duration)**2
    # Resume from the newly observed velocity, never the pre-gap extrapolation.
    next_output = integrator.update(observation(10+duration+.1, vx=-.2))
    assert next_output.pose.pose.position.x == pytest.approx(-.02)
    assert next_output.pose.pose.position.y == pytest.approx(0.)


def test_covariance_cannot_shrink_or_discard_reported_correlations():
    integrator = ContinuousOdometry()
    first = integrator.update(observation(10, vx=.4, wz=.3))
    low_uncertainty = observation(10.1, vx=.4, wz=.3)
    for index in (0, 7, 35):
        low_uncertainty.pose.covariance[index] = .001
    low_uncertainty.pose.covariance[1] = low_uncertainty.pose.covariance[6] = .0002
    next_output = integrator.update(low_uncertainty)
    for index in (0, 7, 35):
        assert next_output.pose.covariance[index] > first.pose.covariance[index]
    assert next_output.pose.covariance[1] == next_output.pose.covariance[6] == .0002
    high_uncertainty = observation(10.2)
    high_uncertainty.pose.covariance[0] = 5.
    assert integrator.update(high_uncertainty).pose.covariance[0] > 5.


def test_out_of_order_and_duplicate_stamps_do_not_replace_the_motion_baseline():
    integrator = ContinuousOdometry()
    integrator.update(observation(10, vx=.4))
    assert integrator.update(observation(9, vx=-2.)) is None
    assert integrator.update(observation(10, vx=-2.)) is None
    output = integrator.update(observation(10.1, vx=.4))
    assert output.pose.pose.position.x == pytest.approx(.04)


def test_yaw_wrap_produces_a_normalized_planar_quaternion():
    integrator = ContinuousOdometry()
    integrator.update(observation(10, wz=.3))
    for index in range(1, 251):
        output = integrator.update(observation(10+index*.1, wz=.3))
    assert yaw(output) == pytest.approx(math.atan2(math.sin(7.5), math.cos(7.5)))
    q = output.pose.pose.orientation
    assert q.x == q.y == 0.
    assert q.z*q.z + q.w*q.w == pytest.approx(1.)
