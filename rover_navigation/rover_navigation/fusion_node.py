"""
Validate independent measurements, then expose measured-health EKF odometry.

The OdomInfo-compatible output is explicitly fusion health, not an RTAB match.
It shares each output odometry timestamp for the existing ExternalNav boundary.
"""

from copy import deepcopy
import json
import math

from geometry_msgs.msg import TransformStamped, TwistWithCovarianceStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rtabmap_msgs.msg import OdomInfo
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, String
from tf2_ros import TransformBroadcaster
from rover_navigation.continuous_odometry import ContinuousOdometry
from rover_navigation.forward_travel import ForwardTravelConsistency

from rover_navigation.fusion_health import (
    MeasurementHealth,
    seconds,
    valid_motion,
    lidar_velocity_valid,
    gyro_covariance,
    same_trajectory,
    motion_covariance,
    rotate_planar_covariance,
)


class FusionInputs(Node):
    def __init__(self):
        super().__init__('fusion_inputs')
        self.timeout = self.declare_parameter('measurement_timeout_s', 1.5).value
        self.health = MeasurementHealth(self.timeout)
        weighting = self.declare_parameter('forward_travel_weighting', True).value
        self.forward_travel = ForwardTravelConsistency(enabled=weighting)
        self.pending = {s: ({}, {}) for s in ('visual', 'lidar')}
        self.recovering = {'visual': True, 'lidar': True}
        self.last_input = {}
        self.last_good = {}
        self.last_accepted = {}
        self.offsets = {}
        self.filtered = None
        self.navigation_stopped = True
        self.continuous = ContinuousOdometry(
            both_sensors_fresh=self.both_sensors_fresh if weighting else None)
        self.create_subscription(Bool, '/navigation/stop_latched', self.on_navigation_stop, 1)
        self.visual_reference = None
        self.source_stats = {s: dict(accepted=0, velocity_rejected=0, invalid=0, reanchors=0)
                             for s in ('visual', 'lidar')}
        self.last_status_time = 0.0
        self.output = self.create_publisher(Odometry, '/odom', 10)
        self.info = self.create_publisher(OdomInfo, '/localization/odom_info', 10)
        self.status = self.create_publisher(
            String, '/localization/fusion_status',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.tf = TransformBroadcaster(self)
        self.measurements = {}
        for source, namespace in (('visual', '/vo'), ('lidar', '/lio')):
            self.measurements[source] = self.create_publisher(
                Odometry, f'/localization/{source}_measurement', 10)
            self.create_subscription(
                Odometry, namespace + '/odom',
                lambda m, s=source: self.on_odom(s, m), qos_profile_sensor_data)
            self.create_subscription(
                OdomInfo, namespace + '/odom_info_lite',
                lambda m, s=source: self.on_info(s, m), qos_profile_sensor_data)
        self.gyro = self.create_publisher(Imu, '/localization/fcu_gyro', 20)
        self.lateral_constraint = self.create_publisher(
            TwistWithCovarianceStamped, '/localization/lateral_constraint', 10)
        self.last_constraint_stamp = None
        self.create_subscription(Imu, '/mavros/imu/data_raw',
                                 self.on_gyro, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odometry/filtered', self.on_filtered,
                                 qos_profile_sensor_data)
        self.create_timer(0.1, self.check_health)
        self.last_status = None

    def now_seconds(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_navigation_stop(self, msg):
        self.navigation_stopped = msg.data

    def both_sensors_fresh(self, stamp):
        # The visual pose is already validated at this acquisition. Check the
        # other tracker independently and never use predictions to extend time.
        now = self.now_seconds()
        return (not self.navigation_stopped and 0. <= now - stamp <= .5
                and set(self.health.active(now)) == {'visual', 'lidar'}
                and 0. <= now - self.last_accepted.get('lidar', -math.inf) <= .5)

    def on_odom(self, source, msg):
        self.pair(source, msg, is_info=False)

    def on_info(self, source, msg):
        self.pair(source, msg, is_info=True)

    def invalidate_bad_clock(self, source, now):
        # Revoke tracking immediately. Only real data acquired after this
        # receipt may restore it. A corrupt future stamp must never become
        # the ordering watermark for the following healthy measurements.
        self.health.invalidate_at_receipt(source, now)
        self.forward_travel.reset(source)
        self.last_input[source] = max(now, self.last_input.get(source, now))
        self.recovering[source] = True

    def pair(self, source, msg, *, is_info):
        odoms, infos = self.pending[source]
        header_stamp = msg.header.stamp
        # Distinct ROS stamps can round to the same floating-point second.
        key = header_stamp.sec * 1_000_000_000 + header_stamp.nanosec
        stamp, now = seconds(header_stamp), self.now_seconds()
        # Check each half when it arrives. Waiting for its counterpart can
        # otherwise make a measurement from the future appear old enough.
        if now-stamp < -0.1:
            odoms.pop(key, None)
            infos.pop(key, None)
            if is_info:
                self.source_stats[source]['invalid'] += 1
            self.invalidate_bad_clock(source, now)
            self.check_health()
            return
        if is_info and msg.lost:
            if self.health.update(source, stamp, False):
                self.forward_travel.omit(source, key)
                self.recovering[source] = True
            self.check_health()
        cache = infos if is_info else odoms
        cache[key] = msg
        if len(cache) > 12:
            del cache[next(iter(cache))]
        if key not in odoms or key not in infos:
            return
        odom, info = odoms.pop(key), infos.pop(key)
        valid = (not info.lost and math.isfinite(info.interval) and info.interval >= 0.
                 and valid_motion(odom, now, self.timeout))
        rejected_velocity = False
        if source == 'lidar' and valid:
            reference = self.visual_reference
            visual_twist = None
            time_difference = 0.0
            if (reference is not None and 'visual' in self.health.active(self.now_seconds())
                    and abs(stamp-seconds(reference.header.stamp)) < 0.8):
                visual_twist = reference.twist.twist
                time_difference = stamp - seconds(reference.header.stamp)
            rejected_velocity = not lidar_velocity_valid(
                odom.twist.twist, visual_twist, time_difference)
        previous = self.last_input.get(source)
        if previous is not None and stamp <= previous:
            return
        self.last_input[source] = stamp
        if rejected_velocity:
            self.source_stats[source]['velocity_rejected'] += 1
            self.forward_travel.omit(source, key)
            # An excluded ICP delta is not an explicit tracker reset. Preserve
            # the last accepted observation's ORIGINAL timestamp; repeated bad
            # samples expire naturally and never refresh measurement health.
            return
        if not valid:
            self.source_stats[source]['invalid'] += 1
            self.forward_travel.omit(source, key)
            self.health.update(source, stamp, False)
            self.recovering[source] = True
            return
        if self.recovering[source] or (previous is not None and stamp - previous > self.timeout):
            good = self.last_good.get(source)
            continuing = good is not None and same_trajectory(
                good[0], good[1], odom, info.distance_travelled)
            self.recovering[source] = False
            if not continuing:
                # Only a real reset changes the source origin. Re-anchoring a
                # brief tracking loss mixes incompatible poses in EKF history.
                self.source_stats[source]['reanchors'] += 1
                self.forward_travel.reset(source)
                self.align_source(source, odom)
                if source == 'visual':
                    self.continuous.heading_reference.reset_reference()
                self.last_good[source] = (odom, info.distance_travelled)
                return  # The reset-derived first velocity is not a measurement.
        self.last_good[source] = (odom, info.distance_travelled)
        if not self.health.update(source, stamp, True):
            return
        if source == 'visual':
            self.visual_reference = odom
        output = deepcopy(odom)
        # Each local trajectory has its own origin. Re-anchor only on start or
        # recovery, to the continuous EKF trajectory at the measurement time.
        # EKF uses measured body twist from both sources, never correlated
        # pose and velocity together. Aligned poses remain diagnostic only.
        x, y, angle = self.offsets[source]
        c, s = math.cos(angle), math.sin(angle)
        p = odom.pose.pose.position
        output.header.frame_id = 'odom'
        output.pose.pose.position.x = x + c * p.x - s * p.y
        output.pose.pose.position.y = y + s * p.x + c * p.y
        output.pose.pose.position.z = 0.0
        yaw = angle + self.yaw(odom.pose.pose.orientation)
        output.pose.pose.orientation.x = output.pose.pose.orientation.y = 0.0
        output.pose.pose.orientation.z = math.sin(yaw / 2)
        output.pose.pose.orientation.w = math.cos(yaw / 2)
        covariance = rotate_planar_covariance(odom.pose.covariance, c, s)
        # Local registration uncertainty floors, not claimed global accuracy.
        for i in (0, 7, 35):
            covariance[i] = max(covariance[i], 0.05 ** 2)
        output.pose.covariance = covariance
        if source == 'visual':
            # Compare the independent camera orientation with OUR history at
            # acquisition time, before latency-weighted twist-only EKF fusion.
            self.continuous.heading_reference.observe(
                stamp, output.pose.pose.position.x, output.pose.pose.position.y, yaw)
        # Twist is already expressed in child_frame_id=base_link; do not
        # rotate it with the independent odometry-origin alignment.
        visual_healthy = 'visual' in self.health.active(self.now_seconds())
        output.twist.covariance = motion_covariance(
            output.twist.covariance, source,
            visual_healthy=visual_healthy, age=self.now_seconds()-stamp, interval=info.interval)
        observed = self.forward_travel.record(
            source, key, output.twist.twist.linear.x, info.interval
        )
        if (source == 'lidar' and observed
                and self.forward_travel.uncertain_lidar(visual_healthy, info.icp_inliers_ratio)):
            # A weak scan consistently missed forward travel measured by the camera.
            # Keep this measurement and all its other axes and cross covariances.
            output.twist.covariance[0] *= 9.0
        self.last_accepted[source] = stamp
        self.source_stats[source]['accepted'] += 1
        self.measurements[source].publish(output)
        # Rear axle Ackermann kinematics: a single explicit lateral constraint,
        # not two falsified sensor velocities. Only accepted observations drive
        # it; it cannot make health valid or sustain gyro-only dead reckoning.
        if self.last_constraint_stamp is None or stamp-self.last_constraint_stamp >= .08:
            constraint = TwistWithCovarianceStamped()
            constraint.header.stamp = odom.header.stamp
            constraint.header.frame_id = 'base_link'
            constraint.twist.covariance[7] = .05 ** 2
            self.lateral_constraint.publish(constraint)
            self.last_constraint_stamp = stamp

    @staticmethod
    def yaw(q):
        return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def align_source(self, source, odom):
        x = y = yaw = 0.0
        sample = self.continuous.heading_reference.sample(seconds(odom.header.stamp))
        if sample is not None:
            x, y, yaw = sample[:3]
        elif self.filtered is not None:
            f = self.filtered
            yaw = self.yaw(f.pose.pose.orientation)
            dt = seconds(odom.header.stamp) - seconds(f.header.stamp)
            dt = max(-self.timeout, min(self.timeout, dt))
            v, w = f.twist.twist.linear, f.twist.twist.angular
            x = f.pose.pose.position.x + dt * (math.cos(yaw) * v.x - math.sin(yaw) * v.y)
            y = f.pose.pose.position.y + dt * (math.sin(yaw) * v.x + math.cos(yaw) * v.y)
            yaw += dt * w.z
        angle = yaw - self.yaw(odom.pose.pose.orientation)
        p = odom.pose.pose.position
        self.offsets[source] = (x - math.cos(angle) * p.x + math.sin(angle) * p.y,
                                y - math.sin(angle) * p.x - math.cos(angle) * p.y, angle)

    def on_gyro(self, msg):
        # MAVROS raw gyro is independent of FCU ExternalNav pose/velocity.
        # The board is mounted FLU-aligned; never fuse its compass/EKF yaw back.
        if msg.header.frame_id not in ('base_link', 'base_link_frd'):
            return
        if not - 0.1 <= self.now_seconds() - seconds(msg.header.stamp) <= 0.5:
            return
        covariance = gyro_covariance(
            msg.angular_velocity_covariance, msg.header.frame_id == 'base_link_frd')
        if not math.isfinite(msg.angular_velocity.z) or covariance is None:
            return
        output = deepcopy(msg)
        if output.header.frame_id == 'base_link_frd':
            output.angular_velocity.y *= -1
            output.angular_velocity.z *= -1
        output.header.frame_id = 'base_link'
        output.orientation_covariance[0] = -1.0
        output.linear_acceleration_covariance[0] = -1.0
        output.angular_velocity_covariance = covariance
        self.gyro.publish(output)

    def on_filtered(self, msg):
        now = self.now_seconds()
        active = self.health.active(now)
        if not active or not valid_motion(msg, now, 0.5):
            self.continuous.mark_gap()
            return
        if msg.header.frame_id != 'odom':
            return
        q = msg.pose.pose.orientation
        if not all(math.isfinite(v) for v in (q.x, q.y, q.z, q.w)):
            return
        if abs(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w - 1) > 0.01:
            return
        # Even a twist-only EKF retrospectively corrects position through its
        # state cross-covariance. Steering must see integrated filtered motion,
        # not those internal position jumps when a delayed source recovers.
        msg = self.continuous.update(msg)
        if msg is None:
            return
        q = msg.pose.pose.orientation
        self.filtered = msg
        self.output.publish(msg)
        info = OdomInfo()
        info.header = msg.header
        info.lost = False
        self.info.publish(info)
        transform = TransformStamped()
        transform.header = msg.header
        transform.child_frame_id = 'base_link'
        p = msg.pose.pose.position
        transform.transform.translation.x = p.x
        transform.transform.translation.y = p.y
        transform.transform.translation.z = p.z
        transform.transform.rotation = q
        self.tf.sendTransform(transform)

    def check_health(self):
        active = self.health.active(self.now_seconds())
        reference = self.continuous.heading_reference
        reference.check_grace_deadline(self.now_seconds())
        if not active:
            self.continuous.mark_gap()
            info = OdomInfo()
            info.header.stamp = self.get_clock().now().to_msg()
            info.header.frame_id = 'odom'
            info.lost = True
            self.info.publish(info)
        now = self.now_seconds()
        if active != self.last_status or now-self.last_status_time >= 1.0:
            state = {
                'valid_sources': active,
                'prediction_only': not bool(active),
                'visual_reference': {
                    'disagreement_latched': reference.disagreement_latched,
                    'accepted': reference.accepted,
                    'rejected': reference.rejected,
                    'lateral_error_m': reference.lateral_error,
                    'yaw_error_rad': reference.yaw_error,
                },
                'weighting': 'camera_priority' if 'visual' in active else 'lidar_fallback',
                'sources': {
                    s: {
                        **counts,
                        'last_accepted_age_s': (
                            round(now - self.last_accepted[s], 3)
                            if s in self.last_accepted
                            else None
                        ),
                    }
                    for s, counts in self.source_stats.items()
                },
            }
            self.status.publish(String(data=json.dumps(state)))
            self.last_status, self.last_status_time = active, now


def main(args=None):
    rclpy.init(args=args)
    node = FusionInputs()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
