"""Real EKF + DDS with synthetic sensors; no FCU or actuator publisher."""

import math
from pathlib import Path
import subprocess
import time
from types import SimpleNamespace

from geometry_msgs.msg import TwistWithCovarianceStamped
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rtabmap_msgs.msg import OdomInfo
from sensor_msgs.msg import Imu

from rover_navigation.fusion_node import FusionInputs
from rover_navigation.fusion_health import motion_covariance


def isolate_fusion_test(monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', '88')
    monkeypatch.setenv('RMW_IMPLEMENTATION', 'rmw_cyclonedds_cpp')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '0')
    monkeypatch.setenv('CYCLONEDDS_URI', '<CycloneDDS><Domain><General><Interfaces>'
                       '<NetworkInterface name="lo"/></Interfaces>'
                       '<AllowMulticast>false</AllowMulticast></General>'
                       '<Discovery><ParticipantIndex>auto</ParticipantIndex>'
                       '<Peers><Peer Address="localhost"/></Peers></Discovery>'
                       '</Domain></CycloneDDS>')


def test_scan_weight_uses_measured_travel_and_preserves_fallback(monkeypatch):
    isolate_fusion_test(monkeypatch)
    rclpy.init()
    fusion = FusionInputs()
    messages = []
    fusion.measurements['lidar'] = SimpleNamespace(publish=messages.append)
    now = 100.
    monkeypatch.setattr(fusion, 'now_seconds', lambda: now)

    def pair(source, tick, speed, ratio=.2):
        odom, info = Odometry(), OdomInfo()
        odom.header.stamp.sec, odom.header.stamp.nanosec = divmod(
            100_000_000_000+tick*100_000_000, 10**9)
        info.header.stamp = odom.header.stamp
        info.interval, info.icp_inliers_ratio = .1, ratio
        odom.child_frame_id, odom.header.frame_id = 'base_link', source+'_odom'
        odom.pose.pose.orientation.w = 1.
        odom.twist.twist.linear.x = speed
        odom.twist.covariance[0] = .28 if source == 'lidar' else .01
        odom.twist.covariance[1] = odom.twist.covariance[6] = .001
        odom.twist.covariance[35] = .2
        fusion.on_odom(source, odom)
        fusion.on_info(source, info)
        return odom

    def check(tick, speed, scale, ratio=.2):
        count = len(messages)
        raw = pair('lidar', tick, speed, ratio)
        assert len(messages) == count+1
        expected = motion_covariance(raw.twist.covariance, 'lidar', interval=.1)
        expected[0] *= scale
        assert list(messages[-1].twist.covariance) == pytest.approx(expected)
        assert messages[-1].header.stamp == raw.header.stamp
        assert messages[-1].twist.twist == raw.twist.twist
        assert raw.twist.covariance[0] == .28

    try:
        pair('visual', 0, .24)
        pair('lidar', 0, .24)
        for tick in range(1, 51):
            now = 100+tick*.1
            pair('visual', tick, .24)
            check(tick, .24, 1.)
        for tick in range(51, 103):
            now = 100+tick*.1
            pair('visual', tick, .24)
            if tick <= 70:
                check(tick, .02, 1.)  # Less than two windows of conflicting motion.
            elif tick >= 98:
                check(tick, .02, 9.)
            else:
                pair('lidar', tick, .02)
        now = 110.3
        pair('visual', 103, .24)
        check(103, .02, 1., ratio=.60)
        now = 110.4
        lost = OdomInfo(lost=True)
        lost.header.stamp.sec, lost.header.stamp.nanosec = 110, 400_000_000
        fusion.on_info('visual', lost)
        check(104, .02, 1.)
        now = 110.5
        check(105, .6, 1.)  # Healthy independent scan is still accepted.
        count = len(messages)
        now = 110.6
        pair('lidar', 106, .8)
        assert len(messages) == count and fusion.source_stats['lidar']['velocity_rejected'] == 1
    finally:
        fusion.destroy_node()
        rclpy.shutdown()


def test_tracker_clock_spike_requires_fresh_matched_measurements(monkeypatch):
    isolate_fusion_test(monkeypatch)
    rclpy.init()
    fusion = FusionInputs()
    base = 1_795_000_000_000_000_000
    now = base
    monkeypatch.setattr(fusion, 'now_seconds', lambda: now / 1e9)

    def inputs(name, ns):
        odom, info = Odometry(), OdomInfo()
        odom.header.stamp.sec, odom.header.stamp.nanosec = divmod(ns, 10**9)
        info.header.stamp.sec, info.header.stamp.nanosec = divmod(ns, 10**9)
        odom.header.frame_id, odom.child_frame_id = name + '_odom', 'base_link'
        odom.pose.pose.orientation.w = 1.
        return odom, info

    def deliver(name, ns):
        odom, info = inputs(name, ns)
        fusion.on_odom(name, odom)
        fusion.on_info(name, info)

    sources = ('visual', 'lidar')
    try:
        for offset in (0, 100_000_000):
            now = base + offset
            for name in sources:
                deliver(name, now)
        assert set(fusion.health.active(fusion.now_seconds())) == set(sources)

        now += 100_000_000
        odom, info = inputs('visual', now)
        info.header.stamp.nanosec += 1
        before = fusion.source_stats['visual']['accepted']
        fusion.on_info('visual', info)
        fusion.on_odom('visual', odom)
        assert fusion.source_stats['visual']['accepted'] == before
        fusion.on_info('visual', inputs('visual', now)[1])
        assert fusion.source_stats['visual']['accepted'] == before + 1

        now += 200_000_000
        future = now + 3600 * 10**9
        # A lost notification may arrive without odometry. A nominally good
        # pair from the future also cannot count as a new observation.
        _, info = inputs('visual', future)
        info.lost = True
        fusion.on_info('visual', info)
        deliver('lidar', future)
        assert fusion.health.active(fusion.now_seconds()) == []
        for name in sources:
            deliver(name, now - 50_000_000)
        assert fusion.health.active(fusion.now_seconds()) == []

        now += 100_000_000
        for name in sources:
            deliver(name, now)
        assert set(fusion.health.active(fusion.now_seconds())) == set(sources)

        # A cached packet cannot become trustworthy simply because its
        # timestamp has caught up with the clock before the other half arrives.
        future = now + 500_000_000
        odom, info = inputs('visual', future)
        fusion.on_odom('visual', odom)
        now = future
        fusion.on_info('visual', info)
        assert fusion.health.active(fusion.now_seconds()) == ['lidar']
        now += 100_000_000
        deliver('visual', now)
        assert set(fusion.health.active(fusion.now_seconds())) == set(sources)
    finally:
        fusion.destroy_node()
        rclpy.shutdown()


def test_independent_loss_and_pose_reset_keep_continuous_measured_odometry(monkeypatch, tmp_path):
    isolate_fusion_test(monkeypatch)
    from ament_index_python.packages import get_package_share_directory
    config = Path(get_package_share_directory('rover_navigation')) / 'config/local_ekf.yaml'
    assert config.is_file(), config
    log_path = tmp_path / 'ekf.log'
    log = log_path.open('w')
    ekf = subprocess.Popen(['/opt/ros/humble/lib/robot_localization/ekf_node', '--ros-args',
                            '-r', '__node:=local_ekf', '--params-file', str(config)],
                           stdout=log, stderr=subprocess.STDOUT)
    rclpy.init()
    fusion, source = FusionInputs(), Node('synthetic_motion')
    executor = SingleThreadedExecutor()
    executor.add_node(fusion)
    executor.add_node(source)
    pubs = {s: (source.create_publisher(Odometry, f'/{ns}/odom', 10),
                source.create_publisher(OdomInfo, f'/{ns}/odom_info_lite', 10))
            for s, ns in [('visual', 'vo'), ('lidar', 'lio')]}
    output, status, constraints, lidar_measurements = [], [], [], []
    gyros = []
    source.create_subscription(Imu, '/localization/fcu_gyro', gyros.append,
                               qos_profile_sensor_data)
    source.create_subscription(Odometry, '/odom', output.append, qos_profile_sensor_data)
    source.create_subscription(OdomInfo, '/localization/odom_info', status.append,
                               qos_profile_sensor_data)
    source.create_subscription(TwistWithCovarianceStamped, '/localization/lateral_constraint',
                               constraints.append, qos_profile_sensor_data)
    source.create_subscription(Odometry, '/localization/lidar_measurement',
                               lidar_measurements.append, qos_profile_sensor_data)
    start = time.monotonic()

    def run(duration, good, reset_camera=False, fixed_elapsed=None, lidar_bias=0.0,
            lidar_vy=0.0, velocity=0.3, visual_delay=0.0, lidar_vx=None, visual_every=1,
            visual_y=0.0, visual_yaw=0.0):
        end, next_publish = time.monotonic() + duration, 0.0
        cycle = 0
        while time.monotonic() < end:
            now = time.monotonic()
            if now >= next_publish:
                stamp = source.get_clock().now().to_msg()
                gyro = Imu()
                gyro.header.stamp, gyro.header.frame_id = stamp, 'base_link_frd'
                gyro.angular_velocity_covariance[8] = .04
                fusion.on_gyro(gyro)
                for name, (odom_pub, info_pub) in pubs.items():
                    if name == 'visual' and cycle % visual_every:
                        continue
                    sensor_stamp = stamp
                    if name == 'visual' and visual_delay:
                        from rclpy.time import Time
                        sensor_stamp = Time(nanoseconds=source.get_clock().now().nanoseconds
                                            - int(visual_delay * 1e9)).to_msg()
                    info = OdomInfo()
                    info.header.stamp, info.lost = sensor_stamp, name not in good
                    info_pub.publish(info)
                    if name in good:
                        msg = Odometry()
                        msg.header.stamp, msg.header.frame_id = sensor_stamp, name + '_odom'
                        msg.child_frame_id = 'base_link'
                        msg.pose.pose.orientation.w = 1.0
                        if name == 'visual':
                            msg.pose.pose.position.y = visual_y
                            msg.pose.pose.orientation.z = math.sin(visual_yaw / 2)
                            msg.pose.pose.orientation.w = math.cos(visual_yaw / 2)
                        msg.pose.pose.position.x = velocity * \
                            (now - start - (visual_delay if name == 'visual' else 0)
                             if fixed_elapsed is None else fixed_elapsed)
                        if name == 'lidar':
                            msg.pose.pose.position.x += lidar_bias
                        if name == 'visual' and reset_camera:
                            msg.pose.pose.position.x += 100.0
                        msg.twist.twist.linear.x = velocity if fixed_elapsed is None else 0.0
                        if name == 'lidar':
                            msg.twist.twist.linear.y = lidar_vy
                            if lidar_vx is not None:
                                msg.twist.twist.linear.x = lidar_vx
                        for i in (0, 7, 14, 21, 28, 35):
                            msg.pose.covariance[i] = msg.twist.covariance[i] = 0.0025
                        odom_pub.publish(msg)
                next_publish = now + 0.1
                cycle += 1
            executor.spin_once(timeout_sec=0.01)

    def startup_diagnostics():
        details = {
            'ekf_exit': ekf.poll(), 'config': str(config),
            'nodes': source.get_node_names(),
            'visual_subscribers': fusion.measurements['visual'].get_subscription_count(),
            'filtered_publishers': source.count_publishers('/odometry/filtered'),
            'paired_measurements': fusion.source_stats,
            'ekf_log': log_path.read_text(errors='replace')[-3000:],
        }
        return '\n'.join(f'{key}: {value}' for key, value in details.items())

    try:
        # DDS discovery and EKF startup precede the fixed-duration motion trial.
        # Start measuring only once a real sensor pair has produced filtered output.
        deadline = time.monotonic() + 12.0
        while not output and time.monotonic() < deadline:
            assert ekf.poll() is None, startup_diagnostics()
            run(.2, {'visual', 'lidar'})
        assert output, startup_diagnostics()
        output.clear()
        run(4.0, {'visual', 'lidar'})
        assert len(output) > 20, startup_diagnostics()
        assert abs(output[-1].twist.twist.linear.x - 0.3) < 0.08
        assert constraints
        # Two independent trackers at the same acquisition time produce one
        # shared rear-axle model constraint, not two fictitious observations.
        constraint_stamps = [m.header.stamp.sec * 10**9 + m.header.stamp.nanosec
                             for m in constraints]
        assert all(b-a >= 79_999_000 for a, b in zip(constraint_stamps, constraint_stamps[1:]))
        assert all(m.header.frame_id == 'base_link' and m.twist.twist.linear.y == 0.
                   and m.twist.covariance[7] > 0 for m in constraints)
        # A brief explicit VO loss retains its original trajectory on return.
        offset = fusion.offsets['visual']
        run(.3, {'lidar'})
        run(.7, {'visual', 'lidar'})
        assert fusion.offsets['visual'] == offset
        status.clear()
        before = len(output)
        run(2.0, {'lidar'})
        assert len(output) > before + 20
        assert status and not any(m.lost for m in status)
        assert abs(output[-1].twist.twist.linear.x - 0.3) < 0.08
        before = len(output)
        run(2.0, {'visual', 'lidar'}, reset_camera=True)
        assert len(output) > before + 20
        xs = [m.pose.pose.position.x for m in output]
        assert max(abs(b - a) for a, b in zip(xs, xs[1:])) < 0.12
        assert output[-1].pose.covariance[0] < 0.1
        # Camera is unavailable and one short burst of invalid ICP velocity
        # arrives. Reject it without revoking the recent good scan immediately.
        status.clear()
        run(0.4, {'lidar'}, lidar_vy=.9)
        assert status and not any(m.lost for m in status)
        # Rejected scans must NOT renew the last-good timestamp indefinitely.
        run(1.8, {'lidar'}, lidar_vy=.9)
        assert status[-1].lost
        before = len(output)
        before_constraints = len(constraints)
        run(.3, {'lidar'}, lidar_vy=.9)
        assert len(output) == before
        assert len(constraints) == before_constraints  # Rejected ICP cannot renew the model.
        run(1.0, {'lidar'})
        assert not status[-1].lost
        # Reproduce independent accumulated-position disagreement while both
        # sensors report a stopped rover. Lidar's +67 cm origin/drift must not
        # pull the EKF away from the camera pose or generate phantom speed.
        fixed_elapsed = time.monotonic()-start
        run(2.0, {'visual', 'lidar'}, reset_camera=True, fixed_elapsed=fixed_elapsed)
        stopped_x = output[-1].pose.pose.position.x
        run(3.0, {'visual', 'lidar'}, reset_camera=True,
            fixed_elapsed=fixed_elapsed, lidar_bias=.67)
        assert abs(output[-1].pose.pose.position.x-stopped_x) < .08
        assert max(abs(m.twist.twist.linear.x) for m in output[-20:]) < .05

        # Actual failure: ICP inferred near 0.9 m/s sideways while VO stayed still.
        before = len(output)
        run(2.0, {'visual', 'lidar'}, reset_camera=True,
            fixed_elapsed=fixed_elapsed, lidar_vy=.9)
        assert len(output) > before+15
        assert max(abs(m.twist.twist.linear.y) for m in output[-20:]) < .05
        assert abs(output[-1].pose.pose.position.y) < .08

        # Accepted low-level ICP noise (not an outlier) must be weighted by
        # its measured uncertainty rather than overpower stationary VO.
        run(3.0, {'visual', 'lidar'}, reset_camera=True,
            fixed_elapsed=fixed_elapsed, lidar_vy=.10)
        assert max(abs(m.twist.twist.linear.y) for m in output[-10:]) < .035
        # Preserve the actual ICP observation for diagnosis; the separate
        # model constraint must not silently rewrite measured sideways motion.
        assert lidar_measurements[-1].twist.twist.linear.y == .10
        assert constraints[-1].twist.twist.linear.y == 0.

        # Nov 15: faster ICP updates repeatedly tugged the stopped vehicle
        # away from slower, delayed but healthy camera motion estimates.
        # Exercise both longitudinal signs; camera priority must still permit
        # the independent reverse fallback tested below when VO is lost.
        for noisy_vx in (-.10, .10):
            run(3.0, {'visual', 'lidar'}, reset_camera=True,
                fixed_elapsed=fixed_elapsed, lidar_vx=noisy_vx, lidar_vy=.10,
                visual_every=3, visual_delay=.5)
            assert max(abs(m.twist.twist.linear.x) for m in output[-10:]) < .02
            assert max(abs(m.twist.twist.linear.y) for m in output[-10:]) < .02

        # Without camera observations, lidar + gyro must support actual
        # signed reverse motion, not merely publish stationary predictions.
        # Restore lidar after the deliberately invalid 2 s burst above before
        # dropping camera; otherwise both sources are legitimately lost.
        run(1.0, {'visual', 'lidar'}, reset_camera=True, fixed_elapsed=fixed_elapsed)
        status.clear()
        run(2.0, {'lidar'}, velocity=-.3)
        x = output[-1].pose.pose.position.x
        run(1.0, {'lidar'}, velocity=-.3)
        assert output[-1].pose.pose.position.x < x-.2
        assert abs(output[-1].twist.twist.linear.x + .3) < .08
        assert not any(m.lost for m in status)
        assert gyros and gyros[-1].angular_velocity_covariance[8] == .04

        # Field failure on Nov 15: lidar lost tracking while VO latency fell
        # from ~0.8 s to ~0.3 s. Delayed absolute pose used to yank the current
        # local frame forward and trip the unchanged ExternalNav guard.
        run(3.0, {'visual', 'lidar'}, velocity=.5, visual_delay=.8)
        run(2.0, {'visual'}, velocity=.5, visual_delay=.8)
        delayed_start = len(output) - 1
        run(2.0, {'visual'}, velocity=.5, visual_delay=.2)
        from rover_navigation.external_navigation import StreamHealth, convert_odometry
        from rover_navigation.fusion_health import seconds
        health = StreamHealth()
        for msg in output[delayed_start:]:
            stamp = seconds(msg.header.stamp)
            health.accept(convert_odometry(msg, (0., 0., 0.)), stamp, stamp)
        assert output[-1].pose.pose.position.x > output[delayed_start].pose.pose.position.x + .7

        run(0.5, set())
        before = len(output)
        before_constraints = len(constraints)
        run(1.0, set())
        assert len(output) == before  # EKF predictions do not fake valid measurements.
        assert len(constraints) == before_constraints
        assert status[-1].lost
        assert fusion.health.active(fusion.now_seconds()) == []
        assert ekf.poll() is None

        # Use stationary inputs so the two poses differ only in heading.
        stopped_at = time.monotonic() - start
        run(1.5, {'visual', 'lidar'}, fixed_elapsed=stopped_at)
        before = len(output)
        status.clear()
        run(2.5, {'visual', 'lidar'}, fixed_elapsed=stopped_at, visual_yaw=.30)
        reference = fusion.continuous.heading_reference
        assert abs(reference.yaw_error) > .20 and abs(reference.lateral_error) < .45
        assert reference.disagreement_latched
        assert len(output) > before + 15
        assert status and not any(msg.lost for msg in status)

        before = len(output)
        status.clear()
        run(2.0, {'visual', 'lidar'}, fixed_elapsed=stopped_at, visual_y=.7)
        assert abs(reference.lateral_error) > .60
        assert len(output) > before + 15
        assert status and not any(msg.lost for msg in status)
    finally:
        executor.shutdown()
        fusion.destroy_node()
        source.destroy_node()
        rclpy.shutdown()
        ekf.terminate()
        ekf.wait(timeout=10)
        log.close()
