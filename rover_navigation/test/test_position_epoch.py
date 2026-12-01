"""Freshly rebroadcast old coordinates must not revive a rover's map position."""
from copy import deepcopy
import math
import time
from types import SimpleNamespace

from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
import pytest
from rtabmap_msgs.msg import Info
from tf2_msgs.msg import TFMessage
from std_srvs.srv import Trigger

from rover_navigation.registration_progress import RegistrationProgress
from test_guard_readiness import ros_time

pytest_plugins = ('test_guard_readiness',)


def accepted_pose(guard, stamp):
    pose = PoseWithCovarianceStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = ros_time(stamp).to_msg()
    pose.pose = deepcopy(guard.odom.pose)
    guard.localization_callback(pose)


def native(guard):
    guard.native_localization_only = guard.native_localization_initialized = True
    guard.resume_active = False
    guard.registration_progress = RegistrationProgress()


@pytest.mark.parametrize('trigger_order', ['pose_first', 'info_first', 'tf_first'])
def test_map_correction_jump_needs_a_new_capture_without_clearing_motion_stop(
    strict_runtime, trigger_order
):
    guard, update, transforms, _, commands = strict_runtime
    native(guard)
    accepted_pose(guard, 12.)
    original = deepcopy(transforms['map', 'odom'])
    guard.tf_callback(TFMessage(transforms=[original]))
    if trigger_order == 'pose_first':
        accepted_pose(guard, 12.5)
    elif trigger_order == 'info_first':
        info = Info(loop_closure_id=464)
        info.header.stamp = ros_time(12.5).to_msg()
        guard.info_callback(info)
    changed = deepcopy(original)
    changed.transform.translation.x = 1.
    guard.tf_callback(TFMessage(transforms=[changed]))
    assert guard.latched and commands[-1] == 0.
    assert guard.runtime_health_reason(position_only=True).endswith('map_correction_jump')
    boundary = guard.position_epoch_after_stamp_ns/1e9
    assert boundary == (12. if trigger_order == 'tf_first' else 12.5)
    update(13.2)  # Fresh unchanged TF/odom cannot restore an unknown map pose.
    info = Info(loop_closure_id=465)
    info.header.stamp = ros_time(13.).to_msg()
    guard.info_callback(info)
    accepted_pose(guard, boundary)  # The triggering or replayed same stamp is insufficient.
    assert guard.runtime_health_reason(position_only=True).endswith('map_correction_jump')
    accepted_pose(guard, boundary+.1)
    assert guard.runtime_health_reason(position_only=True) == ''
    assert guard.native_localization_initialized  # Retain historical evidence.
    assert guard.latched and not guard.tracking_stop_latched  # Original restart policy.


@pytest.mark.parametrize('same_stamp', [False, True])
def test_odom_producer_reset_stops_and_old_delayed_camera_cannot_restore_current_position(
    strict_runtime, same_stamp
):
    guard, update, _, readiness, commands = strict_runtime
    native(guard)
    accepted_pose(guard, 13.)
    previous = deepcopy(guard.odom)
    previous.pose.pose.position.x = 30.
    update(13.2)
    guard.odom = previous
    reset = deepcopy(previous)
    reset.header.stamp = ros_time(13.1 if same_stamp else 13.2).to_msg()
    reset.pose.pose.position.x = 0.
    guard.odometry_callback(reset)
    assert guard.latched and guard.tracking_stop_latched
    assert not readiness[-1] and commands[-1] == 0.
    assert guard.position_epoch_after_stamp_ns == 13_200_000_000
    assert (
        guard.odom.pose.pose.position.x == 0.0
    )  # Follow the new epoch without repeated reset detection.
    update(13.3)
    accepted_pose(guard, 13.15)  # This accepted delayed image was captured before reset.
    accepted_pose(guard, 13.2)   # Exact epoch boundary cannot confirm continuity either.
    assert guard.runtime_health_reason(position_only=True).endswith('odometry_frame_discontinuity')
    accepted_pose(guard, 13.25)
    assert guard.runtime_health_reason(position_only=True) == ''
    assert guard.latched and guard.tracking_stop_latched


def test_normal_curves_stationary_motion_and_bounded_noise_add_no_position_epoch_or_stop(
    strict_runtime,
):
    guard, update, _, readiness, commands = strict_runtime
    native(guard)
    accepted_pose(guard, 13.)
    for tick in range(1, 81):
        elapsed = tick*.05
        previous = deepcopy(guard.odom)
        update(13.1+elapsed)
        guard.odom = previous
        sample = deepcopy(previous)
        sample.header.stamp = ros_time(13.1+elapsed).to_msg()
        yaw = .28*elapsed
        sample.pose.pose.position.x = .4/.28*math.sin(yaw)
        sample.pose.pose.position.y = .4/.28*(1-math.cos(yaw))
        sample.pose.pose.orientation.z, sample.pose.pose.orientation.w = math.sin(
            yaw/2), math.cos(yaw/2)
        guard.odometry_callback(sample)
        guard.tick()
        assert not guard.latched
        assert not getattr(guard, 'position_epoch_reason', '')
        assert readiness[-1] and commands[-1] == .4
    # A small pose perturbation fits the explicit estimator-noise allowance.
    previous = deepcopy(guard.odom)
    update(17.15)
    guard.odom = previous
    noise = deepcopy(previous)
    noise.header.stamp = ros_time(17.15).to_msg()
    noise.pose.pose.position.x += .2
    guard.odometry_callback(noise)
    assert not guard.latched and guard.runtime_health_reason(position_only=True) == ''


def test_short_sensor_receipt_gap_needs_no_new_map_match(strict_runtime):
    guard, update, _, _, _ = strict_runtime
    native(guard)
    accepted_pose(guard, 13.)
    guard.odom_info_time = ros_time(12.)
    guard.tick()
    assert not getattr(guard, 'position_epoch_reason', '')
    update(13.4)
    guard.odom_info_time = ros_time(12.)
    guard.tick()
    assert not guard.latched and not getattr(guard, 'position_epoch_reason', '')
    update(13.45)
    guard.tick()
    assert guard.runtime_health_reason(position_only=True) == ''


@pytest.mark.parametrize('persistent', [True, False])
def test_rtabmap_lost_packet_uses_same_stop_as_lost_info(strict_runtime, persistent):
    guard, update, _, readiness, commands = strict_runtime
    native(guard)
    guard.tracking_loss_grace_s = .5
    last_good = guard.odom
    packet = Odometry()
    packet.header.frame_id, packet.child_frame_id = 'odom', 'base_link'
    packet.header.stamp = ros_time(13.1).to_msg()
    packet.pose.pose.orientation.w = 0.
    packet.pose.covariance = packet.twist.covariance = [
        9999. if i % 7 == 0 else 0. for i in range(36)]
    guard.odometry_callback(packet)
    assert guard.odom is last_good and guard.odom_rejection == 'visual_odometry_lost'
    assert not guard.latched and not readiness[-1] and commands[-1] == 0.
    if persistent:
        update(13.65)
        guard.odometry_callback(packet)
        assert (
            guard.tracking_stop_latched
            and guard.position_epoch_reason == 'visual_odometry_lost'
        )
        return
    guard.odometry_callback(deepcopy(last_good))
    assert guard.tracking_health_reason() == 'visual_odometry_lost'
    update(13.3)
    good = deepcopy(guard.odom)
    guard.odom_info.header.stamp = packet.header.stamp
    guard.odometry_callback(good)
    assert guard.tracking_health_reason() == 'visual_odometry_lost'
    guard.odom_info.header.stamp = good.header.stamp
    guard.tick()
    assert guard.tracking_health_reason() == '' and not guard.latched
    assert not getattr(guard, 'position_epoch_reason', '') and commands[-1] == 0.


@pytest.mark.parametrize('age,skew,recoverable', [
    (1.3, .05, True), (1.3, .35, False), (1.6, .05, False), (-.3, 0., False),
])
def test_native_delayed_odom_tf_stops_until_fresh(strict_runtime, age, skew, recoverable):
    guard, update, transforms, readiness, commands = strict_runtime
    native(guard)
    accepted_pose(guard, 13.)
    update(14.)
    transforms['odom', 'base_link'].header.stamp = ros_time(14.-age).to_msg()
    guard.odom.header.stamp = ros_time(14.-age+skew).to_msg()
    guard.odom_info.header.stamp = guard.odom.header.stamp
    guard.tick()
    assert not readiness[-1] and commands[-1] == 0.
    assert bool(getattr(guard, 'position_epoch_reason', '')) == (not recoverable)
    assert guard.latched == (not recoverable)
    update(14.2)
    guard.tick()
    assert (guard.runtime_health_reason(position_only=True) == '') == recoverable
    assert commands[-1] == 0.  # The old command cannot resume the interrupted goal.


def test_prolonged_tracking_gap_stays_unknown_after_fresh_odom_until_new_capture(strict_runtime):
    guard, update, _, _, _ = strict_runtime
    native(guard)
    accepted_pose(guard, 13.)
    guard.odom_info_time = ros_time(11.5)
    guard.tick()
    boundary = guard.position_epoch_after_stamp_ns/1e9
    update(13.7)
    guard.odom_info_time = ros_time(11.5)
    guard.tick()
    assert guard.tracking_stop_latched
    update(14.)
    guard.tick()
    assert guard.runtime_health_reason(position_only=True).startswith(
        'waiting_native_localization_after_')
    accepted_pose(guard, boundary)
    assert guard.runtime_health_reason(position_only=True).startswith(
        'waiting_native_localization_after_')
    accepted_pose(guard, boundary+.1)
    assert guard.runtime_health_reason(position_only=True) == ''
    assert guard.tracking_stop_latched


def test_fcu_unready_alone_preserves_pose_but_cannot_conceal_simultaneous_tracking_loss(
    strict_runtime,
):
    guard, update, _, _, _ = strict_runtime
    native(guard)
    accepted_pose(guard, 13.)
    guard.require_externalnav, guard.externalnav_ready = True, False
    guard.externalnav_at = time.monotonic()
    guard.localization_state_pub = SimpleNamespace(publish=lambda msg: None)
    guard.publish_localization_state()
    assert guard.position_was_valid
    guard.tick()
    assert not getattr(guard, 'position_epoch_reason', '')
    assert guard.runtime_health_reason(position_only=True) == ''
    guard.odom_info_time = ros_time(11.5)
    guard.tick()
    assert guard.position_epoch_reason == 'stale_odom_info'
    update(14.)
    guard.externalnav_ready, guard.externalnav_at = True, time.monotonic()
    assert guard.runtime_health_reason().startswith('waiting_native_localization_after_')
    assert guard.runtime_health_reason(position_only=True).startswith(
        'waiting_native_localization_after_')


@pytest.mark.parametrize('previous_departure_ready', [False, True])
def test_fcu_unready_cannot_hide_map_tf_gap_or_restore_position_from_fresh_tf_alone(
        strict_runtime, previous_departure_ready):
    guard, update, transforms, readiness, commands = strict_runtime
    native(guard)
    accepted_pose(guard, 13.)
    guard.ever_ready = previous_departure_ready
    guard.require_externalnav, guard.externalnav_ready = True, False
    guard.externalnav_at = time.monotonic()
    guard.localization_state_pub = SimpleNamespace(publish=lambda msg: None)
    guard.publish_localization_state()
    assert guard.position_was_valid
    guard.tick()
    assert not getattr(guard, 'position_epoch_reason', '')
    assert guard.runtime_health_reason(position_only=True) == ''
    update(16.)
    transforms['map', 'odom'].header.stamp = ros_time(13.).to_msg()
    guard.tick()
    assert guard.position_epoch_reason == 'stale_tf_map_odom'
    assert not readiness[-1] and commands[-1] == 0.
    boundary = guard.position_epoch_after_stamp_ns/1e9

    # A restarted broadcaster can immediately publish fresh identity/old TF.
    # Even FCU recovery cannot turn that into evidence of a current map pose.
    update(16.1)
    guard.externalnav_ready, guard.externalnav_at = True, time.monotonic()
    guard.tick()
    assert guard.runtime_health_reason(position_only=True).endswith('stale_tf_map_odom')
    assert not readiness[-1] and commands[-1] == 0.
    accepted_pose(guard, boundary)
    assert guard.runtime_health_reason(position_only=True).endswith('stale_tf_map_odom')
    accepted_pose(guard, boundary+.05)
    assert guard.runtime_health_reason(position_only=True) == ''


def test_initial_registration_before_any_verified_display_allows_startup_gap_and_large_correction(
    strict_runtime,
):
    guard, update, transforms, _, _ = strict_runtime
    native(guard)
    guard.ever_ready = guard.position_was_valid = False
    guard.require_externalnav, guard.externalnav_ready = True, False
    guard.externalnav_at = time.monotonic()
    accepted_pose(guard, 13.)  # Native pose may precede its first corrected TF.
    update(16.)
    transforms['map', 'odom'].header.stamp = ros_time(13.).to_msg()
    guard.tick()
    assert not getattr(guard, 'position_epoch_reason', '')
    original = deepcopy(transforms['map', 'odom'])
    guard.tf_callback(TFMessage(transforms=[original]))
    first_correction = deepcopy(original)
    first_correction.header.stamp = ros_time(16.).to_msg()
    first_correction.transform.translation.x = 20.
    guard.tf_callback(TFMessage(transforms=[first_correction]))
    assert not guard.latched
    assert not getattr(guard, 'position_epoch_reason', '')


def test_new_goal_or_tracking_stop_ack_cannot_bypass_unverified_coordinate_epoch(strict_runtime):
    guard, update, _, readiness, commands = strict_runtime
    native(guard)
    accepted_pose(guard, 13.)
    guard.invalidate_position_epoch('odometry_frame_discontinuity', 13_100_000_000)
    guard.latched = guard.tracking_stop_latched = True
    guard.active_goals = set()
    guard.odom.twist.twist.linear.x = guard.odom.twist.twist.angular.z = 0.
    response = guard.acknowledge_tracking_stop(None, Trigger.Response())
    assert not response.success and guard.tracking_stop_latched
    # Even an administrative latch clear/new direct ROS goal cannot make the
    # old registration authorize a changed local coordinate frame.
    guard.latched = guard.tracking_stop_latched = False
    guard.active_goals = {b'new-direct-ros-goal'}
    update(17.)
    guard.path_clear = True
    guard.tick()
    assert not readiness[-1] and commands[-1] == 0.
    assert guard.health_reason().endswith('odometry_frame_discontinuity')
    accepted_pose(guard, 13.1)
    assert guard.health_reason().endswith('odometry_frame_discontinuity')
    accepted_pose(guard, 16.9)
    assert guard.health_reason() == ''


def test_native_restart_counter_rollback_requires_new_capture_even_with_fresh_unchanged_tf(
    strict_runtime,
):
    guard, update, _, readiness, commands = strict_runtime
    native(guard)
    accepted_pose(guard, 13.)
    previous = Info(ref_id=10080, loop_closure_id=8916)
    previous.header.stamp = ros_time(13.).to_msg()
    guard.info_callback(previous)
    restarted = Info(ref_id=10001, loop_closure_id=0)
    restarted.header.stamp = ros_time(13.1).to_msg()
    guard.info_callback(restarted)
    assert guard.position_epoch_reason == 'native_localization_restart'
    assert guard.latched and guard.tracking_stop_latched
    assert not readiness[-1] and commands[-1] == 0.
    update(13.3)
    accepted_pose(guard, 13.1)
    assert guard.health_reason().endswith('native_localization_restart')
    accepted_pose(guard, 13.2)
    assert guard.health_reason() == ''
    assert guard.latched


def test_first_query_matched_map_id_changes_and_delayed_info_cannot_fake_a_restart(strict_runtime):
    guard, _, _, _, commands = strict_runtime
    native(guard)
    for stamp, ref_id, matched_id in ((12.9, 100, 8916), (13., 101, 1),
                                      (12.8, 1, 1), (13.05, 0, 0), (13.1, 102, 464)):
        info = Info(ref_id=ref_id, loop_closure_id=matched_id)
        info.header.stamp = ros_time(stamp).to_msg()
        guard.info_callback(info)
    assert not guard.latched and commands[-1] == .4
    assert not getattr(guard, 'position_epoch_reason', '')
    assert guard.last_native_info_cursor == (13_100_000_000, 102)


def test_healthy_native_tick_validates_tracking_and_tf_once(strict_runtime, monkeypatch):
    guard, update, _, _, _ = strict_runtime
    native(guard)
    accepted_pose(guard, 13.)
    update(13.1)
    calls = []
    lookup = guard.tf_buffer.lookup_transform

    def counted(parent, child, stamp):
        calls.append((parent, child))
        return lookup(parent, child, stamp)

    monkeypatch.setattr(guard.tf_buffer, 'lookup_transform', counted)
    guard.tick()
    assert sorted(calls) == sorted([
        ('base_link', 'camera_link'), ('map', 'odom'), ('odom', 'base_link'), ('map', 'base_link')
    ])
