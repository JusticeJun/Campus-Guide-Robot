"""Independent measurements, scan visibility and Ackermann obstacle constraints."""
import math
from pathlib import Path

from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
import pytest
import yaml

from rover_navigation.fusion_health import (
    MeasurementHealth, valid_motion, motion_covariance, rotate_planar_covariance,
)
from rover_navigation.lidar_filter_node import crop_scan, mask_near_returns
from rover_navigation.lidar_navigation import configure_obstacles
from rover_navigation.path_validation import apply_obstacle_clearance


@pytest.mark.parametrize('angle', [-math.pi, -.7, 0., .7, math.pi / 2])
def test_planar_covariance_rotation_retains_all_cross_correlations(angle):
    import numpy as np
    generator = np.random.default_rng(17)
    c, s = math.cos(angle), math.sin(angle)
    rotation = np.eye(6)
    rotation[:2, :2] = [[c, -s], [s, c]]
    for _ in range(10):
        factor = generator.normal(size=(6, 6))
        covariance = factor @ factor.T
        original = covariance.ravel().tolist()
        output = rotate_planar_covariance(original, c, s)
        assert np.array(output).reshape(6, 6) == pytest.approx(
            rotation @ covariance @ rotation.T, abs=1e-12)
        assert original == covariance.ravel().tolist()


def test_camera_loss_does_not_promote_the_same_lidar_measurement():
    covariance = [0.] * 36
    camera = motion_covariance(covariance, 'visual')
    assisted = motion_covariance(covariance, 'lidar', visual_healthy=True)
    fallback = motion_covariance(covariance, 'lidar', visual_healthy=False)
    assert assisted[0] == assisted[7] == .5 ** 2
    assert camera[0] == camera[35] == .05 ** 2
    assert fallback == assisted
    assert fallback[35] == assisted[35] == .15 ** 2
    covariance[0] = 2.
    covariance[35] = .7
    covariance[1] = covariance[6] = .003
    output = motion_covariance(covariance, 'lidar', visual_healthy=True)
    assert output[0] == 2. and output[35] == .7
    assert output[1] == output[6] == .003
    assert covariance[7] == 0.  # Do not mutate the raw sensor observation.


@pytest.mark.parametrize('source', ['visual', 'lidar'])
def test_old_interval_averaged_velocity_has_more_uncertainty_without_changing_raw_data(source):
    covariance = [0.] * 36
    covariance[1] = covariance[6] = .001
    original = covariance.copy()
    fresh = motion_covariance(covariance, source)
    delayed = motion_covariance(covariance, source, age=.5, interval=.2)
    older = motion_covariance(covariance, source, age=.8, interval=.4)
    for index in (0, 7, 35):
        assert delayed[index] > fresh[index]
        assert older[index] > delayed[index]
    # Averaging across an interval matters even when delivery is immediate.
    averaged = motion_covariance(covariance, source, interval=.4)
    assert averaged[0] > fresh[0]
    assert delayed[1] == delayed[6] == .001
    assert covariance == original


def test_rear_axle_constraint_is_fused_once_separately_from_sensor_velocity():
    params = yaml.safe_load((Path(__file__).parents[1] / 'config/local_ekf.yaml').read_text())[
        'local_ekf']['ros__parameters']
    for key in ('odom0_config', 'odom1_config'):
        assert params[key][6]  # Both trackers still measure signed forward speed.
        assert not params[key][7]  # Raw lateral noise is not the kinematic constraint.
    assert params['twist0'] == '/localization/lateral_constraint'
    assert [i for i, enabled in enumerate(params['twist0_config']) if enabled] == [7]


def test_camera_loss_keeps_lidar_but_predictions_cannot_keep_tracking_alive():
    state = MeasurementHealth(1.5)
    state.update('visual', 10, True)
    state.update('lidar', 10.1, True)
    state.update('visual', 10.2, False)
    assert state.active(10.3) == ['lidar']
    assert state.active(11.7) == []
    assert not state.update('lidar', 9, True)
    state.update('lidar', 11.8, False)
    assert state.active(11.8) == []
    state.update('visual', 11.9, True)
    assert state.active(12) == ['visual']


def test_stale_nonfinite_or_failed_odometry_is_not_fused():
    msg = Odometry()
    msg.header.stamp.sec = 10
    msg.child_frame_id = 'base_link'
    msg.pose.pose.orientation.w = 1.0
    assert valid_motion(msg, 10.5)
    assert not valid_motion(msg, 12)
    msg.twist.twist.linear.x = float('nan')
    assert not valid_motion(msg, 10.5)
    msg.twist.twist.linear.x = 0.3
    msg.pose.covariance[0] = 9999
    assert not valid_motion(msg, 10.5)


def test_front_200_crop_preserves_ray_time_and_blind_rear_is_not_free_space():
    scan = LaserScan()
    scan.header.stamp.sec = 10
    scan.angle_min = -math.pi
    scan.angle_max = math.pi
    scan.angle_increment = math.pi / 180
    scan.time_increment = 0.001
    scan.range_min, scan.range_max = 0.15, 12.0
    scan.ranges, scan.intensities = [2.0] * 361, [1.0] * 361
    front = crop_scan(scan)
    assert len(front.ranges) in (199, 200, 201)
    assert front.angle_min == pytest.approx(-math.radians(100), abs=0.02)
    assert front.angle_max == pytest.approx(math.radians(100), abs=0.02)
    assert front.header.stamp.nanosec == pytest.approx(80000000, abs=1000001)
    assert len(front.intensities) == len(front.ranges)
    assert all(v == 2 for v in front.ranges)
    scan.ranges[180] = 0.05
    assert any(math.isnan(v) for v in crop_scan(scan).ranges)
    assert scan.header.stamp.nanosec == 0


@pytest.mark.parametrize('angle,edge', [
    (0., .18), (math.pi / 2, .255), (-math.pi / 2, .255), (math.pi, .44),
])
def test_body_edge_and_independent_output_buffers(angle, edge):
    import numpy as np
    center = np.float32(edge)
    distances = [float(np.nextafter(center, np.float32(0.))),
                 float(np.nextafter(center, np.float32(1.)))]
    scan = LaserScan()
    scan.header.frame_id = 'laser'
    scan.header.stamp.sec = 10
    scan.range_max = 12.
    scan.angle_min = angle
    scan.angle_increment = 1e-12
    scan.angle_max = angle + scan.angle_increment
    scan.ranges = distances
    scan.intensities = [1., 2.]
    front = crop_scan(scan, half_angle_deg=180.)
    assert math.isnan(front.ranges[0])
    assert front.ranges[1] == distances[1]
    front.header.frame_id = 'changed'
    front.header.stamp.sec = 20
    front.ranges[1] = 0.
    front.intensities[0] = 0.
    assert scan.header.frame_id == 'laser' and scan.header.stamp.sec == 10
    assert list(scan.ranges) == distances
    assert list(scan.intensities) == [1., 2.]


def test_navigation_radial_mask_covers_whole_sector_and_preserves_safety_scan():
    import numpy as np
    scan = LaserScan()
    scan.angle_min, scan.angle_max = -math.pi, math.pi
    scan.angle_increment = math.pi / 180.
    scan.range_min, scan.range_max = .15, 12.
    edge = float(np.float32(.35))
    outside = float(np.nextafter(np.float32(.35), np.float32(1.)))
    for value in (.19, edge, outside, math.inf):
        scan.ranges = [value] * 361
        front = crop_scan(scan)
        original = front.ranges[:]
        masked = mask_near_returns(front)
        if value <= edge:
            assert all(math.isnan(v) for v in masked.ranges)
        else:
            assert all(v == value for v in masked.ranges)
        assert np.array_equal(front.ranges, original, equal_nan=True)
        assert masked.range_min == pytest.approx(.35)
        assert front.range_min == pytest.approx(.15)


def test_front_crop_respects_measured_lidar_offset_at_front_body_edge():
    scan = LaserScan()
    scan.header.frame_id = 'laser'
    scan.range_min, scan.range_max = 0.15, 12.0
    scan.angle_min = math.atan2(0.20, 0.18)
    scan.angle_increment = 1e-6
    scan.angle_max = scan.angle_min + scan.angle_increment
    # With the lidar at x=.35, the rays straddle the x=.53 mask edge
    # while both remain inside its lateral limits.
    scan.ranges = [math.hypot(0.18, 0.20) * factor for factor in (0.99, 1.01)]

    front = crop_scan(scan)

    assert math.isnan(front.ranges[0])
    assert front.ranges[1] == scan.ranges[1]


def test_obstacles_change_both_costmaps_without_changing_speed_or_turn_radius():
    params = yaml.safe_load((Path(__file__).parents[1] / 'config/nav2_rtab.yaml').read_text())
    speed = params['controller_server']['ros__parameters']['FollowPath']['desired_linear_vel']
    configure_obstacles(params)
    apply_obstacle_clearance(params, lidar_obstacles=True)
    for name in ('local_costmap', 'global_costmap'):
        c = params[name][name]['ros__parameters']
        assert c['plugins'].index('obstacle_layer') < c['plugins'].index('inflation_layer')
        assert c['obstacle_layer']['front_scan']['clearing']
        assert c['obstacle_layer']['front_scan']['inf_is_valid']
        assert c['obstacle_layer']['footprint_clearing_enabled']
    controller = params['controller_server']['ros__parameters']['FollowPath']
    assert controller['desired_linear_vel'] == speed
    assert controller['allow_reversing']
    assert controller['maximum_reverse_speed'] == .32
    assert params['velocity_smoother']['ros__parameters']['min_velocity'] == [-.32, 0., -.288]
    assert params['planner_server']['ros__parameters'][
        'GridBased']['minimum_turning_radius'] == 2.0
    planner = params['planner_server']['ros__parameters']['GridBased']
    assert not planner['downsample_costmap'] and planner['downsampling_factor'] == 1
    assert not planner['cache_obstacle_heuristic']
    assert not planner['allow_unknown']
    assert planner['motion_model_for_search'] == 'REEDS_SHEPP'
    assert planner['reverse_penalty'] == 2.0 and planner['change_penalty'] == 0.0
    assert params['global_costmap']['global_costmap']['ros__parameters']['update_frequency'] == 5.0
    assert params['local_costmap']['local_costmap']['ros__parameters']['resolution'] == 0.05


def test_saved_map_progress_settings_do_not_hide_stalls_or_reject_short_manoeuvres():
    params = yaml.safe_load((Path(__file__).parents[1] / 'config/nav2_rtab.yaml').read_text())
    progress = params['controller_server']['ros__parameters']['progress_checker']
    progress.update(required_movement_radius=0.5, movement_time_allowance=600.)
    configure_obstacles(params)
    assert progress['required_movement_radius'] == .15
    assert progress['movement_time_allowance'] == 10.


def test_rotated_lidar_masks_vehicle_rear_even_when_sector_wraps():
    scan = LaserScan()
    scan.angle_min, scan.angle_max = -math.pi, math.pi
    scan.angle_increment = math.pi / 180
    scan.range_max = 12.0
    scan.ranges = [2.0] * 361
    front = crop_scan(scan, sensor_yaw=math.pi)
    assert math.isnan(front.ranges[180])  # laser forward is vehicle rear
    assert math.isfinite(front.ranges[0]) and math.isfinite(front.ranges[-1])


def test_fixed_scan_geometry_uses_fresh_range_limits_rays_and_timestamps():
    scan = LaserScan()
    scan.angle_min, scan.angle_max = -math.pi, math.pi
    scan.angle_increment = math.pi / 180
    scan.time_increment = .001
    scan.range_min, scan.range_max = .15, 12.
    scan.ranges, scan.intensities = [2.] * 361, [1.] * 361
    first = crop_scan(scan)

    scan.header.stamp.sec, scan.header.stamp.nanosec = 20, 990000000
    scan.time_increment = .002
    scan.range_max = 1.
    scan.ranges[180], scan.ranges[181] = .8, math.inf
    scan.intensities[180] = 5.
    second = crop_scan(scan)
    offset = round((second.angle_min - scan.angle_min) / scan.angle_increment)
    middle = 180 - offset
    assert math.isnan(second.ranges[middle - 1])
    assert list(second.ranges[middle:middle + 2]) == pytest.approx([.8, math.inf])
    assert second.intensities[middle] == 5.
    assert (second.header.stamp.sec, second.header.stamp.nanosec) == divmod(
        20990000000 + round(offset * scan.time_increment * 1e9), 1000000000)
    assert first.ranges[middle] == 2. and first.intensities[middle] == 1.


def test_lidar_bad_sideways_motion_is_rejected_without_disabling_reverse_fallback():
    from geometry_msgs.msg import Twist
    from rover_navigation.fusion_health import lidar_velocity_valid
    lidar, visual = Twist(), Twist()
    lidar.linear.x = .2
    lidar.linear.y = .9
    assert not lidar_velocity_valid(lidar, visual)
    assert not lidar_velocity_valid(lidar)  # Impossible rear-axle lateral motion.
    lidar.linear.y = 0.
    lidar.linear.x = -.35
    assert lidar_velocity_valid(lidar)
    assert not lidar_velocity_valid(lidar, visual)  # Same-time disagreement.
    assert lidar_velocity_valid(lidar, visual, .3)  # Real acquisition-time lag.
    lidar.linear.x = .9
    assert not lidar_velocity_valid(lidar, visual)


def test_delayed_camera_during_direction_change_is_not_lidar_failure():
    from geometry_msgs.msg import Twist
    from rover_navigation.fusion_health import lidar_velocity_valid
    lidar, visual = Twist(), Twist()
    visual.linear.x, lidar.linear.x = .3, -.3
    assert not lidar_velocity_valid(lidar, visual)  # Same-time disagreement.
    assert lidar_velocity_valid(lidar, visual, .6)
    assert lidar_velocity_valid(lidar, visual, -.6)
    lidar.linear.y = .9
    assert not lidar_velocity_valid(lidar, visual, .6)  # Lateral slip still rejected.
    lidar.linear.y, lidar.linear.x = 0., -2.
    assert not lidar_velocity_valid(lidar, visual, .6)


def test_gyro_does_not_claim_better_precision_than_sensor_reports():
    from rover_navigation.fusion_health import gyro_covariance
    assert gyro_covariance([0.] * 9)[8] == pytest.approx(.03 ** 2)
    measured = [.01, .002, .003, .002, .02, .004, .003, .004, .2]
    assert gyro_covariance(measured)[8] == .2
    transformed = gyro_covariance(measured, frd=True)
    assert transformed[2] == transformed[6] == -.003
    assert transformed[5] == .004
    assert gyro_covariance([-1.] + [0.] * 8) is None
    assert gyro_covariance([0.] * 8 + [float('nan')]) is None


def test_brief_camera_loss_preserves_trajectory_but_real_reset_does_not():
    from copy import deepcopy
    from rover_navigation.fusion_health import same_trajectory
    a = Odometry()
    a.header.stamp.sec = 10
    a.header.frame_id = 'visual_odom'
    a.pose.pose.orientation.w = 1.
    a.pose.pose.position.x = 2.
    b = deepcopy(a)
    b.header.stamp.sec = 11
    b.pose.pose.position.x = 2.4
    assert same_trajectory(a, 5., b, 5.4)
    assert not same_trajectory(a, 5., b, 0.)  # Native distance counter reset.
    b.pose.pose.position.x = 102.
    assert not same_trajectory(a, 0., b, 0.)  # Producer without a reset counter.


def test_fast_forward_icp_alias_is_rejected_even_without_camera():
    from geometry_msgs.msg import Twist
    from rover_navigation.fusion_health import lidar_velocity_valid
    t = Twist()
    t.linear.x = .5
    assert lidar_velocity_valid(t)
    t.linear.x = 1.1
    assert not lidar_velocity_valid(t)


def test_global_inflation_configuration_matches_registered_runtime_plugin():
    import xml.etree.ElementTree as ET
    from rover_navigation.lidar_navigation import configure_navigation_planning
    root = Path(__file__).parents[2]
    params = yaml.safe_load((root/'rover_navigation/config/nav2_rtab.yaml').read_text())
    configure_navigation_planning(params, lidar_obstacles=True)
    plugin = params['global_costmap']['global_costmap']['ros__parameters']['inflation_layer'][
        'plugin'
    ]
    declared = ET.parse(root/'ackermann_planner/costmap_plugins.xml').findall('class')
    assert plugin in {c.attrib['name'] for c in declared}
