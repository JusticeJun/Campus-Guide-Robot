"""Headless readiness, stationary localization recovery and hard safety stops."""

import json
import math
import struct
import time
import uuid
from pathlib import Path as FilePath

from action_msgs.msg import GoalStatus, GoalStatusArray
from action_msgs.srv import CancelGoal
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from sensor_msgs.msg import LaserScan
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from rcl_interfaces.msg import ParameterDescriptor
from rtabmap_msgs.msg import Info, OdomInfo
from rover_navigation.external_navigation import DriveState
from std_msgs.msg import UInt8, Bool, String, Header
from std_srvs.srv import Trigger, SetBool
from tf2_ros import Buffer, TransformException, TransformListener
from tf2_msgs.msg import TFMessage
import yaml

from rover_navigation.tracking_policy import (
    RECEIPT_GAPS, TRACKING_FAILURES, recoverable, valid_estimate, valid_transform,
)
from rover_navigation.path_validation import (
    path_is_clear,
    read_native_plan,
    shared_footprint,
    valid_native_plan,
)
from rover_navigation.pixhawk_command_adapter_node import bounded_motion
from rover_navigation.speed_policy import MAXIMUM_FORWARD_SPEED, ReverseTravelBudget
from rover_navigation.resume_state import scan_signature, scans_agree, pose_near, yaw_of, boot_id
from rover_navigation.registration_progress import RegistrationProgress
from rover_navigation.startup_pose import LastLocalizationWriter, map_identity


class LocalizationGuard(Node):
    """Guard output upstream of the unchanged Pixhawk command watchdog."""

    def __init__(self):
        super().__init__('localization_guard')
        defaults = FilePath(get_package_share_directory(
            'rover_navigation')) / 'config/nav2_rtab.yaml'
        footprint, padding = shared_footprint(yaml.safe_load(defaults.read_text()))
        for key, value in {
            'maximum_reverse_speed_m_s': 0.0,
            'maximum_reverse_travel_m': 0.0,
            # Deprecated compatibility parameter; RTAB events have no age deadline.
            'localization_timeout_s': 2.0,
            'odometry_timeout_s': 1.0,
            'maximum_position_variance_m2': 0.25,
            'maximum_yaw_variance_rad2': 0.12,
            'stable_duration_s': 3.0,
            'path_timeout_s': 4.0,
            'footprint_padding': float(padding),
            'footprint': json.dumps(footprint),
            'goal_source': 'route',
            'occupancy_topic': '/navigation/route_map',
            'coarse_hint_verified_ready_timeout_s': 2.5,
            'coarse_hint_runtime_odom_tf_timeout_s': 2.0,
        }.items():
            self.declare_parameter(key, value)
        self.coarse_hint_gate_enabled = self.declare_parameter(
            'enable_coarse_hint_handoff', False, ParameterDescriptor(read_only=True)
        ).value
        self.native_localization_only = self.declare_parameter(
            'native_localization_only', False, ParameterDescriptor(read_only=True)
        ).value
        self.require_externalnav = self.declare_parameter('require_externalnav', False).value
        self.externalnav_waiting = False
        self.externalnav_ready = False
        self.externalnav_at = -float('inf')
        if self.require_externalnav:
            self.create_subscription(
                UInt8, '/external_navigation/drive_state', self.externalnav_callback, 1
            )
        self.native_localization_initialized = False
        self.last_native_pose_stamp_ns = 0
        self.position_epoch_after_stamp_ns = 0
        self.position_epoch_reason = ''
        self.position_tracking_fault_active = False
        self.position_was_valid = False
        self.last_native_info_cursor = None
        self.localization_session_id = uuid.uuid4().hex
        self.registration_progress = RegistrationProgress()
        self.last_localization_writer = None
        hint_file = self.declare_parameter('last_localization_hint_file', '',
                                           ParameterDescriptor(read_only=True)).value
        hint_database = self.declare_parameter('localization_source_database', '',
                                               ParameterDescriptor(read_only=True)).value
        hint_occupancy = self.declare_parameter('localization_source_occupancy', '',
                                                ParameterDescriptor(read_only=True)).value
        if hint_file:
            try:
                if not hint_database or not hint_occupancy:
                    raise ValueError(
                        'last localization hint requires the source database and occupancy map')
                # Cache once. Camera/control callbacks never stat/hash/read a map.
                self.last_localization_writer = LastLocalizationWriter(
                    hint_file, map_identity(hint_database, hint_occupancy))
            except (OSError, ValueError, RuntimeError) as error:
                self.get_logger().warning(
                    'Last localization hint storage unavailable: ' + str(error)
                )
        self.resume_checkpoint = json.loads(self.declare_parameter(
            'resume_checkpoint', '{}', ParameterDescriptor(read_only=True)).value)
        self.resume_active = False
        self.resume_scan_since = None
        self.resume_scan_count = 0
        self.resume_last_scan_stamp = None
        self.resume_last_scan_at = None
        self.resume_distance = 0.
        self.resume_distance_limit = float(self.resume_checkpoint.get('distance_budget_m', 0.))
        self.resume_last_xy = None
        self.last_map_correction = None
        self.integrated_pose = self.declare_parameter(
            'integrated_pose', False, ParameterDescriptor(read_only=True)).value
        self.strict_tracking_safety = self.declare_parameter(
            'strict_tracking_safety', False, ParameterDescriptor(read_only=True)
        ).value
        self.covariance_grace_s = self.declare_parameter(
            'covariance_grace_s', 0.0, ParameterDescriptor(read_only=True)
        ).value
        if not math.isfinite(self.covariance_grace_s) or not 0 <= self.covariance_grace_s <= 1.0:
            raise ValueError('covariance_grace_s must be between 0 and 1 second')
        self.odom_covariance_over_since = None
        self.tracking_loss_grace_s = self.declare_parameter(
            'tracking_loss_grace_s', 0.0, ParameterDescriptor(read_only=True)
        ).value
        if (not math.isfinite(self.tracking_loss_grace_s)
                or not 0 <= self.tracking_loss_grace_s <= 3.0):
            raise ValueError('tracking_loss_grace_s must be between 0 and 3 seconds')
        self.tracking_loss_since = None
        self.lost_odom_stamp_ns = 0
        self.map_tf_timeout_s = self.declare_parameter(
            'map_tf_timeout_s', 2.0, ParameterDescriptor(read_only=True)
        ).value
        if not math.isfinite(self.map_tf_timeout_s) or self.map_tf_timeout_s <= 0:
            raise ValueError('map_tf_timeout_s must be finite and positive')
        self.auto_recover_tracking_stop = self.declare_parameter(
            'auto_recover_tracking_stop', True, ParameterDescriptor(read_only=True)
        ).value
        self.tracking_max_age_s = self.declare_parameter(
            'tracking_max_age_s', 2.5, ParameterDescriptor(read_only=True)
        ).value
        if not math.isfinite(self.tracking_max_age_s) or self.tracking_max_age_s <= 0:
            raise ValueError('tracking_max_age_s must be finite and positive')
        self.odom_info = self.odom_info_time = None
        # Used when replacing only this node after a tracking stop. Preserve the
        # stop until normal health/cancellation/stationary acknowledgement passes.
        self.tracking_stop_latched = self.declare_parameter(
            'start_tracking_stop_latched', False, ParameterDescriptor(read_only=True)
        ).value
        self.goal_transition_pending = False
        for name in (
            'coarse_hint_verified_ready_timeout_s',
            'coarse_hint_runtime_odom_tf_timeout_s',
        ):
            value = self.get_parameter(name).value
            if not math.isfinite(value) or value <= 0:
                raise ValueError(name + ' must be finite and positive')
        self.coarse_hint_verified_ready = False
        self.coarse_hint_verified_ready_time = None
        self.runtime_safety_reason = self.localization_ready_reason = ''
        self.final_navigation_ready = False
        self.runtime_stable = False
        self.footprint = json.loads(self.get_parameter('footprint').value)
        self.reverse_budget = ReverseTravelBudget(
            self.get_parameter('maximum_reverse_travel_m').value
        )
        self.loc = self.odom = self.command = self.command_time = None
        self.odom_time = None
        self.odom_rejection = ''
        self.rtab_info = self.rtab_info_time = None
        self.route_map = self.path_time = self.route_time = None
        self.path_clear = False
        self.ever_ready = False
        self.latched = self.tracking_stop_latched
        self.recovering = False
        self.resume_after = None
        self.recovery_started = None
        self.recovery_cause = ''
        self.latch_reason = (
            'tracking stop preserved across guard restart' if self.tracking_stop_latched else ''
        )
        self.goal_outcome = ''
        self.tracked_goal_id = None
        self.stable_since = None
        self.last_reason = ''
        self.goal_source = self.get_parameter('goal_source').value
        if self.goal_source not in ('route', 'nav2'):
            raise ValueError('goal_source must be route or nav2')
        self.active_goals = set()
        self.goal_started = None
        self.cancel_request = None
        self.tf_parent_conflict = False
        self.invalid_tf = False
        self.invalid_tf_frames = set()
        self.create_subscription(TFMessage, '/tf', self.tf_callback, qos_profile_sensor_data)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.publisher = self.create_publisher(Twist, '/cmd_vel_guarded', 10)
        self.operator_paused = False
        self.create_service(SetBool, '/navigation/set_motion_paused', self.set_motion_paused)
        self.ready_pub = self.create_publisher(Bool, '/navigation/ready', 1)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.operator_pause_pub = self.create_publisher(Bool, '/navigation/operator_paused', qos)
        self.operator_pause_pub.publish(Bool(data=False))
        self.stop_latched_pub = self.create_publisher(Bool, '/navigation/stop_latched', qos)
        self.create_subscription(TFMessage, '/tf_static', self.tf_callback, qos)
        self.status_pub = self.create_publisher(String, '/navigation/status', qos)
        self.localization_state_pub = self.create_publisher(
            String, '/navigation/localization_state', qos)
        self.create_timer(.5, self.publish_localization_state)
        if self.coarse_hint_gate_enabled:
            self.coarse_hint_ready_sub = self.create_subscription(
                Bool,
                '/localization/coarse_hint/verified_ready',
                self.coarse_hint_ready_callback,
                1,
            )
        self.create_subscription(
            PoseWithCovarianceStamped,
            '/rtabmap/localization_pose',
            self.localization_callback,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Info, '/rtabmap/info', self.info_callback, qos_profile_sensor_data
        )
        self.create_subscription(
            Odometry, '/odom', self.odometry_callback, qos_profile_sensor_data
        )
        if self.resume_checkpoint:
            self.create_subscription(LaserScan, '/scan_front', self.resume_scan_callback,
                                     qos_profile_sensor_data)
        if self.strict_tracking_safety:
            # Lite preserves tracking status/timing without transporting the
            # feature arrays and local map used only by visualization tools.
            self.create_subscription(
                OdomInfo,
                '/rtabmap/odom_info_lite',
                self.odom_info_callback,
                qos_profile_sensor_data,
            )
        self.create_subscription(Twist, '/cmd_vel', self.command_callback, 10)
        self.create_subscription(
            OccupancyGrid, self.get_parameter('occupancy_topic').value, self.map_callback, qos
        )
        if self.native_localization_only:
            self.create_subscription(Path, '/plan', self.serialized_path_callback, 10, raw=True)
        else:
            self.create_subscription(Path, '/plan', self.path_callback, 10)
        if self.goal_source == 'route':
            self.create_subscription(Bool, '/navigation/route_active', self.route_callback, 1)
        else:
            self.create_subscription(
                GoalStatusArray, '/navigate_to_pose/_action/status', self.goal_status_callback, qos
            )
            self.create_subscription(
                GoalStatusArray, '/navigate_through_poses/_action/status',
                lambda msg: self.goal_status_callback(msg, 'through'), qos)
            self.cancel_client = self.create_client(
                CancelGoal, '/navigate_to_pose/_action/cancel_goal'
            )
            self.cancel_through_client = self.create_client(
                CancelGoal, '/navigate_through_poses/_action/cancel_goal')
            self.cancel_through_request = None
        self.lifecycle_clients = {
            name: self.create_client(GetState, f'/{name}/get_state')
            for name in ('controller_server', 'planner_server', 'bt_navigator')
        }
        self.states = {}
        self.requests = {}
        self.request_times = {}
        self.create_service(Trigger, '/navigation/stop', self.stop_callback)
        self.create_service(
            Trigger, '/navigation/acknowledge_tracking_stop', self.acknowledge_tracking_stop
        )
        self.create_timer(0.5, self.poll_lifecycle)
        self.create_timer(0.05, self.tick)

    def stop_callback(self, request, response):
        self.latched = True
        self.tracking_stop_latched = False
        self.latch_reason = 'operator stop'
        self.ready_pub.publish(Bool(data=False))
        self.report('stop_latched: operator stop')
        self.publisher.publish(Twist())
        response.success = True
        response.message = 'Stopped; restart navigation to clear latch.'
        return response

    def acknowledge_tracking_stop(self, request, response):
        """Operator acknowledgement never resumes the old goal or command."""
        reason = self.health_reason()
        if not self.tracking_stop_latched:
            reason = 'no tracking stop to acknowledge (other stops require restart)'
        elif self.goal_is_active() or self.goal_transition_pending:
            reason = 'wait for the previous goal to finish cancelling'
        elif getattr(self, 'cancel_request', None) is not None and not self.cancel_request.done():
            reason = 'wait for the pending cancellation response'
        elif (getattr(self, 'cancel_through_request', None) is not None
              and not self.cancel_through_request.done()):
            reason = 'wait for the pending waypoint cancellation response'
        elif not reason and not self.runtime_stable:
            reason = 'wait for stable localization'
        elif not reason:
            twist = self.odom.twist.twist
            if math.hypot(twist.linear.x, twist.linear.y) > 0.05 or abs(twist.angular.z) > 0.05:
                reason = 'odometry still reports motion'
        response.success = not reason
        if reason:
            response.message = reason
            return response
        self.latched = self.tracking_stop_latched = False
        self.latch_reason = ''
        self.command = self.command_time = self.path_time = None
        self.path_clear = False
        self.stable_since = None
        self.resume_after = self.get_clock().now()
        self.publisher.publish(Twist())
        response.message = 'Tracking stop acknowledged; wait for ready, then submit a NEW goal.'
        self.tick()
        return response

    def odom_info_callback(self, msg):
        self.odom_info = msg
        self.odom_info_time = self.get_clock().now()
        # Healthy samples refresh state; the 20 Hz timer owns routine checking
        # and command publication. Failures still stop inside this callback.
        if msg.lost or (
            getattr(self, 'strict_tracking_safety', False) and self.tracking_health_reason()
        ):
            self.tick()

    def tracking_health_reason(self):
        if self.odom_rejection:
            return self.odom_rejection
        if self.odom_info is None:
            return 'waiting_odom_info'
        if self.odom_info.lost:
            return 'visual_odometry_lost'
        if not self.recent(self.odom_info_time, self.get_parameter('odometry_timeout_s').value):
            return 'stale_odom_info'
        for msg in (self.odom_info, self.odom):
            if msg is not None and not self.fresh(
                msg.header.stamp, self.tracking_max_age_s, future_tolerance=0.2
            ):
                return 'stale_tracking_stamp'
        lost_stamp = getattr(self, 'lost_odom_stamp_ns', 0)
        if lost_stamp and any(
            msg is None or Time.from_msg(msg.header.stamp).nanoseconds <= lost_stamp
            for msg in (self.odom_info, self.odom)
        ):
            return 'visual_odometry_lost'
        return ''

    def invalidate_position_epoch(self, reason, after_stamp_ns):
        """Old registration evidence cannot confirm a changed coordinate epoch."""
        self.position_epoch_after_stamp_ns = max(
            getattr(self, 'position_epoch_after_stamp_ns', 0),
            getattr(self, 'last_native_pose_stamp_ns', 0), int(after_stamp_ns))
        self.position_epoch_reason = reason

    def confirm_position_epoch(self, msg):
        stamp_ns = Time.from_msg(msg.header.stamp).nanoseconds
        if not 0 < stamp_ns <= self.get_clock().now().nanoseconds+200_000_000:
            return
        self.last_native_pose_stamp_ns = max(
            getattr(self, 'last_native_pose_stamp_ns', 0), stamp_ns)
        if stamp_ns > getattr(self, 'position_epoch_after_stamp_ns', 0):
            self.position_epoch_reason = ''

    def odometry_discontinuity(self, msg):
        previous = self.odom
        if previous is None:
            return False
        elapsed = (
            Time.from_msg(msg.header.stamp) - Time.from_msg(previous.header.stamp)
        ).nanoseconds / 1e9
        if elapsed < 0.:
            return False  # Acquisition-time freshness handles old samples separately.
        p, old = msg.pose.pose, previous.pose.pose
        distance = math.hypot(p.position.x-old.position.x, p.position.y-old.position.y)
        angle = yaw_of(p.orientation)-yaw_of(old.orientation)
        angle = abs(math.atan2(math.sin(angle), math.cos(angle)))
        # Both exceed the vehicle's actual speed/turn limits, with room for
        # measurement noise. Include same-stamp resets, but allow normal curves.
        return distance > .5*elapsed+.3 or angle > .7*elapsed+.25

    def tf_callback(self, msg):
        expected = {'odom': 'map', 'base_link': 'odom', 'camera_link': 'base_link'}
        for tf in msg.transforms:
            if tf.header.frame_id == 'map' and tf.child_frame_id == 'odom' and valid_transform(tf):
                previous = getattr(self, 'last_map_correction', None)
                if previous is not None and self.ever_ready and self.odom is not None:
                    # Compare the correction at the rover, not at a distant odom origin.
                    p = self.odom.pose.pose.position

                    def corrected(t):
                        yaw = yaw_of(t.rotation)
                        return (t.translation.x + math.cos(yaw)*p.x-math.sin(yaw)*p.y,
                                t.translation.y + math.sin(yaw)*p.x+math.cos(yaw)*p.y, yaw)
                    if not pose_near(corrected(tf.transform), corrected(previous), .6, .35):
                        progress = getattr(self, 'registration_progress', None)
                        capture = (
                            round(progress.last_registration * 1e9)
                            if progress is not None and progress.last_registration is not None
                            else 0
                        )
                        boundary = max(capture, getattr(self, 'last_native_pose_stamp_ns', 0))
                        if not boundary:
                            boundary = self.get_clock().now().nanoseconds
                        self.invalidate_position_epoch('map_correction_jump', boundary)
                        self.latched = True
                        self.tracking_stop_latched = False
                        self.latch_reason = (
                            'map correction jump: verify position and restart navigation'
                        )
                        self.ready_pub.publish(Bool(data=False))
                        self.publisher.publish(Twist())
                self.last_map_correction = tf.transform
            if tf.child_frame_id in expected and tf.header.frame_id != expected[tf.child_frame_id]:
                self.tf_parent_conflict = True
            if tf.child_frame_id in expected:
                # tf2 may discard malformed updates and retain an older valid TF.
                if valid_transform(tf):
                    self.invalid_tf_frames.discard(tf.child_frame_id)
                else:
                    self.invalid_tf_frames.add(tf.child_frame_id)
                self.invalid_tf = bool(self.invalid_tf_frames)
        if self.invalid_tf or self.tf_parent_conflict:
            self.tick()

    def resume_scan_callback(self, msg):
        """Restore only a stationary, same-boot handoff whose local scene agrees."""
        if self.resume_active or self.native_localization_initialized:
            return
        data = self.resume_checkpoint
        now = time.monotonic()
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        if self.resume_last_scan_stamp is not None and stamp <= self.resume_last_scan_stamp:
            return
        self.resume_last_scan_stamp = stamp
        previous = getattr(self, 'resume_last_scan_at', None)
        if previous is not None and now-previous > .5:
            self.resume_scan_since = None
            self.resume_scan_count = 0
        self.resume_last_scan_at = now
        valid = False
        try:
            twist = self.odom.twist.twist
            transform = self.tf_buffer.lookup_transform('map', 'base_link', Time())
            p, q = transform.transform.translation, transform.transform.rotation
            saved = data['pose']
            valid = (data['boot_id'] == boot_id()
                     and 0 <= now-float(data['captured_monotonic']) <= 1800
                     and self.fresh(msg.header.stamp, .5)
                     and self.fresh(transform.header.stamp, .5, future_tolerance=.2)
                     and not self.tracking_health_reason()
                     and math.hypot(twist.linear.x, twist.linear.y) <= .03
                     and abs(twist.angular.z) <= .03
                     and pose_near((p.x, p.y, yaw_of(q)), (saved[0], saved[1], saved[5]))
                     and scans_agree(data.get('scan'), scan_signature(msg)))
        except (AttributeError, KeyError, TypeError, ValueError, TransformException):
            pass
        if not valid:
            self.resume_scan_since = None
            self.resume_scan_count = 0
            return
        if self.resume_scan_since is None:
            self.resume_scan_since = now
        self.resume_scan_count += 1
        if now-self.resume_scan_since >= .5 and self.resume_scan_count >= 3:
            self.resume_active = True
            self.get_logger().info(
                'Restored stationary AI pose; live odometry continues, '
                'RTAB matching remains active'
            )

    def publish_localization_state(self):
        stamp_ns = self.get_clock().now().nanoseconds
        progress = self.registration_progress.snapshot(stamp_ns/1e9)
        position_reason = self.runtime_health_reason(position_only=True)
        position_valid = not bool(position_reason)
        if position_valid:
            self.position_was_valid = True
        writer = getattr(self, 'last_localization_writer', None)
        if writer is not None:
            progress['last_position_hint_stamp_ns'] = writer.last_saved_stamp_ns or None
            progress['last_position_hint_error'] = writer.last_error or None
        if not self.native_localization_initialized:
            progress['remaining_distance_m'] = max(
                0.0, self.resume_distance_limit - self.resume_distance
            )
        self.localization_state_pub.publish(String(data=json.dumps({
            'session_id': getattr(self, 'localization_session_id', ''),
            # This is status publication time, not a new camera measurement.
            'stamp_ns': stamp_ns,
            'position_valid': position_valid,
            'position_reason': position_reason,
            'position_epoch_after_stamp_ns': getattr(self, 'position_epoch_after_stamp_ns', 0),
            # Historical initialization evidence, never a per-frame match claim.
            'native_registration': self.native_localization_initialized,
            'native_registration_initialized': self.native_localization_initialized,
            'restored': self.resume_active,
            **progress,
        })))

    def record_registration_event(self, msg, accepted):
        progress = getattr(self, 'registration_progress', None)
        if progress is not None:
            progress.observe(Time.from_msg(msg.header.stamp).nanoseconds/1e9,
                             self.get_clock().now().nanoseconds/1e9, accepted)

    def store_last_localization(self, msg):
        """Save only an accepted camera/map observation, retaining its own stamp."""
        writer = getattr(self, 'last_localization_writer', None)
        if writer is None:
            return
        stamp_ns = Time.from_msg(msg.header.stamp).nanoseconds
        stamp = stamp_ns/1e9
        now_ns = self.get_clock().now().nanoseconds
        if stamp_ns <= 0 or stamp_ns > now_ns+200_000_000:
            return
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        roll = math.atan2(2*(q.w*q.x+q.y*q.z), 1-2*(q.x*q.x+q.y*q.y))
        pitch = math.asin(max(-1., min(1., 2*(q.w*q.y-q.z*q.x))))
        pose = [p.x, p.y, p.z, roll, pitch, yaw_of(q)]
        progress = self.registration_progress
        captured_distance = progress.distance_at(stamp)
        evidence = {
            'frame_id': 'odom', 'base_frame_id': 'base_link',
            'captured_stamp_ns': stamp_ns, 'pose_at_capture': progress.pose_at(stamp),
            'traveled_during_processing_m': (max(0., progress.distance-captured_distance)
                                             if captured_distance is not None else None),
        }
        # ROS acquisition stamps and wall receipt times are distinct evidence.
        # The writer is a latest-only background queue; no disk I/O in this callback.
        writer.submit(pose, stamp_ns, time.time_ns(), evidence)

    def poll_lifecycle(self):
        if self.goal_source == 'nav2' and self.latched:
            # Retry while latched, including goals submitted after an operator stop.
            if self.cancel_client.service_is_ready() and (
                self.cancel_request is None or self.cancel_request.done()
            ):
                self.cancel_request = self.cancel_client.call_async(CancelGoal.Request())
            client = getattr(self, 'cancel_through_client', None)
            if client is not None and client.service_is_ready() and (
                    self.cancel_through_request is None or self.cancel_through_request.done()):
                self.cancel_through_request = client.call_async(CancelGoal.Request())
        for name, client in self.lifecycle_clients.items():
            if name in self.requests:
                if self.recent(self.request_times[name], 1.5):
                    continue
                expired = self.requests.pop(name)
                expired.cancel()
            if not client.service_is_ready():
                continue
            future = client.call_async(GetState.Request())
            self.requests[name] = future
            self.request_times[name] = self.get_clock().now()
            future.add_done_callback(lambda result, key=name: self.lifecycle_result(key, result))

    def lifecycle_result(self, name, future):
        if self.requests.get(name) is not future:
            return  # A delayed response must not overwrite a newer request/state.
        self.requests.pop(name, None)
        self.request_times.pop(name, None)
        try:
            self.states[name] = (future.result().current_state.id, self.get_clock().now())
        except Exception:
            self.states.pop(name, None)

    def localization_callback(self, msg):
        # Optional registration evidence, not an initialization prerequisite.
        # Retain invalid estimates too; an explicit invalid event revokes readiness.
        self.loc = msg
        if getattr(self, 'native_localization_only', False):
            # With pub_loc_pose_only_when_localizing=true, this event is RTAB's
            # accepted registration. Do not impose another quality threshold.
            if msg is not None and valid_estimate(msg, 'map', math.inf, math.inf):
                self.native_localization_initialized = True
                self.confirm_position_epoch(msg)
                self.record_registration_event(msg, True)
                self.store_last_localization(msg)
            return
        if getattr(self, 'coarse_hint_gate_enabled', False):
            return  # Global correctness belongs exclusively to the verifier.
        if msg is not None and not valid_estimate(
            msg,
            'map',
            self.get_parameter('maximum_position_variance_m2').value,
            self.get_parameter('maximum_yaw_variance_rad2').value,
        ):
            self.tick()
        elif msg is not None:
            self.confirm_position_epoch(msg)

    def coarse_hint_ready_callback(self, msg):
        self.coarse_hint_verified_ready = bool(msg.data)
        self.coarse_hint_verified_ready_time = self.get_clock().now()
        self.tick()  # A false verdict revokes output in this callback, not next timer.

    def coarse_hint_localization_reason(self):
        stamp = self.coarse_hint_verified_ready_time
        if stamp is None:
            return 'missing_coarse_hint_verified_ready'
        if not self.recent(
            stamp, self.get_parameter('coarse_hint_verified_ready_timeout_s').value
        ):
            return 'stale_coarse_hint_verified_ready'
        if not self.coarse_hint_verified_ready:
            return 'coarse_hint_verified_ready_false'
        return ''

    def info_callback(self, msg):
        # Auxiliary event data only; Info publication is not a liveness heartbeat.
        self.rtab_info, self.rtab_info_time = msg, self.get_clock().now()
        if getattr(self, 'native_localization_only', False) and msg.ref_id > 0:
            stamp = Time.from_msg(msg.header.stamp).nanoseconds
            now = self.get_clock().now().nanoseconds
            previous = getattr(self, 'last_native_info_cursor', None)
            if 0 < stamp <= now+200_000_000 and (previous is None or stamp > previous[0]):
                # Native refImageId is Memory::_idCount, not the matched map ID.
                # It only increases during processing, including rehearsal.
                self.last_native_info_cursor = (stamp, msg.ref_id)
                if (previous is not None and msg.ref_id < previous[1]
                        and self.native_localization_initialized):
                    self.invalidate_position_epoch('native_localization_restart', max(stamp, now))
                    self.latched = self.tracking_stop_latched = True
                    self.latch_reason = 'tracking loss: native_localization_restart'
                    self.command_time = None
                    self.ready_pub.publish(Bool(data=False))
                    self.publisher.publish(Twist())
        accepted = (
            msg.loop_closure_id > 0 or msg.proximity_detection_id > 0 or msg.landmark_id != 0
        )
        self.record_registration_event(msg, accepted)
        if getattr(self, 'native_localization_only', False) and accepted:
            self.native_localization_initialized = True

    def odometry_callback(self, msg):
        # Only accepted data refreshes the existing receipt watchdog. An invalid
        # burst is equivalent to a gap in usable estimates, not a fresh estimate.
        self.odom_rejection = self.odometry_reason(msg)
        if self.odom_rejection == 'visual_odometry_lost':
            self.lost_odom_stamp_ns = max(getattr(self, 'lost_odom_stamp_ns', 0),
                                          Time.from_msg(msg.header.stamp).nanoseconds)
        if not self.odom_rejection and self.odom is not None:
            incoming = Time.from_msg(msg.header.stamp).nanoseconds
            if self.odometry_discontinuity(msg):
                self.invalidate_position_epoch('odometry_frame_discontinuity',
                                               max(incoming, self.get_clock().now().nanoseconds))
                self.latched = self.tracking_stop_latched = True
                self.latch_reason = 'tracking loss: odometry_frame_discontinuity'
                self.command_time = None
                self.ready_pub.publish(Bool(data=False))
                self.publisher.publish(Twist())
                progress = getattr(self, 'registration_progress', None)
                if progress is not None:
                    progress.history.clear()
                    progress.registration_distance = None
        if getattr(self, 'resume_active',
                   False) and not self.native_localization_initialized and not self.odom_rejection:
            xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)
            if self.resume_last_xy is not None:
                self.resume_distance += math.hypot(xy[0] -
                                                   self.resume_last_xy[0], xy[1] -
                                                   self.resume_last_xy[1])
            self.resume_last_xy = xy
        if not self.odom_rejection:
            self.odom, self.odom_time = msg, self.get_clock().now()
            budget = getattr(self, 'reverse_budget', None)
            if budget is not None and budget.limit > 0:
                pose = msg.pose.pose
                budget.observe(pose.position.x, pose.position.y, yaw_of(pose.orientation))
            progress = getattr(self, 'registration_progress', None)
            if progress is not None:
                p = msg.pose.pose.position
                progress.record_odometry(Time.from_msg(msg.header.stamp).nanoseconds/1e9,
                                         p.x, p.y, yaw_of(msg.pose.pose.orientation))
        if self.odom_rejection or (
            getattr(self, 'strict_tracking_safety', False)
            and not self.fresh(msg.header.stamp, self.tracking_max_age_s, future_tolerance=0.2)
        ):
            self.tick()  # Invalid incoming data stops before the next timer tick.

    def odometry_reason(self, msg):
        if msg is None:
            return 'waiting_odom_localization'
        if msg.header.frame_id != 'odom':
            return 'invalid_odom_frame'
        if msg.child_frame_id != 'base_link':
            return 'invalid_odometry_child_frame'
        if (getattr(self, 'native_localization_only', False)
                and getattr(self, 'strict_tracking_safety', False)
                and not getattr(self, 'integrated_pose', False)
                and msg.pose.pose.orientation.w == 0.0):
            # RTAB-Map emits this empty pose and twist alongside OdomInfo.lost.
            # Route both messages through the same zero-output recovery window.
            empty = Odometry()
            empty.pose.pose.orientation.w = 0.
            lost_cov = [9999. if i % 7 == 0 else 0. for i in range(36)]
            if (
                msg.pose.pose == empty.pose.pose
                and msg.twist.twist == empty.twist.twist
                and list(msg.pose.covariance) == lost_cov
                and list(msg.twist.covariance) == lost_cov
                and self.fresh(msg.header.stamp, self.tracking_max_age_s, future_tolerance=0.2)
            ):
                return 'visual_odometry_lost'
        position_limit = self.get_parameter('maximum_position_variance_m2').value
        yaw_limit = self.get_parameter('maximum_yaw_variance_rad2').value
        if getattr(self, 'integrated_pose', False):
            # Local dead-reckoning uncertainty grows with elapsed time; it is
            # not the uncertainty of the current measured motion. Map matching
            # owns the global frame. Keep structural/invalid-pose checks, then
            # gate fused tracking on fresh sensors and measured twist quality.
            if not valid_estimate(msg, 'odom', 9998., 9998.):
                return 'invalid_odom_pose_or_covariance'
            cov = msg.twist.covariance
            if (not all(math.isfinite(v) for v in cov)
                    or any(cov[i] < 0 for i in (0, 7, 14, 21, 28, 35))
                    or not all(0 < cov[i] <= .25 for i in (0, 7))
                    or not 0 < cov[35] <= .12):
                return 'invalid_odometry_twist'
            self.odom_covariance_over_since = None
        elif valid_estimate(msg, 'odom', position_limit, yaw_limit):
            self.odom_covariance_over_since = None
        else:
            # Delayed VO briefly raises EKF prediction covariance between
            # updates. Only bounded covariance overruns get this grace;
            # bad frames/poses/NaNs/large uncertainty are rejected immediately.
            grace = getattr(self, 'covariance_grace_s', 0.0)
            if (not grace or not self.ever_ready
                    or not valid_estimate(msg, 'odom', 2*position_limit, 2*yaw_limit)):
                return 'invalid_odom_pose_or_covariance'
            now = self.get_clock().now().nanoseconds/1e9
            if getattr(self, 'odom_covariance_over_since', None) is None:
                self.odom_covariance_over_since = now
            if now-self.odom_covariance_over_since >= grace:
                return 'invalid_odom_pose_or_covariance'
        if not all(
            math.isfinite(v)
            for v in (
                msg.twist.twist.linear.x,
                msg.twist.twist.linear.y,
                msg.twist.twist.linear.z,
                msg.twist.twist.angular.x,
                msg.twist.twist.angular.y,
                msg.twist.twist.angular.z,
            )
        ):
            return 'invalid_odometry_twist'
        return ''

    def command_callback(self, msg):
        if self.recovering or self.latched or not self.path_clear:
            return
        self.command, self.command_time = msg, self.get_clock().now()

    def route_callback(self, msg):
        self.route_time = self.get_clock().now() if msg.data else None

    def set_motion_paused(self, request, response):
        self.operator_paused = request.data
        # Drop cached commands on both edges; release requires a fresh command.
        self.command_time = None
        self.publisher.publish(Twist())
        self.operator_pause_pub.publish(Bool(data=request.data))
        response.success = True
        response.message = 'motion paused' if request.data else 'motion pause released'
        return response

    def goal_status_callback(self, msg, source='pose'):
        """Observe the common Nav2 action, independently of which client sent it."""
        statuses = getattr(self, 'goal_status_by_source', {})
        statuses[source] = msg.status_list
        self.goal_status_by_source = statuses
        msg = GoalStatusArray(status_list=[s for values in statuses.values() for s in values])
        executing = {
            bytes(s.goal_info.goal_id.uuid)
            for s in msg.status_list
            if s.status == GoalStatus.STATUS_EXECUTING
        }
        pending = any(
            s.status in (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_CANCELING)
            for s in msg.status_list
        )
        self.goal_transition_pending = pending
        # Preemption/cancellation cannot keep an old path or command enabled.
        active = executing if len(executing) == 1 and not pending else set()
        if active:
            self.tracked_goal_id = next(iter(active))
            self.goal_outcome = ''
        terminal = {
            GoalStatus.STATUS_SUCCEEDED: 'succeeded',
            GoalStatus.STATUS_CANCELED: 'canceled',
            GoalStatus.STATUS_ABORTED: 'aborted',
        }
        for status in msg.status_list:
            if (
                bytes(status.goal_info.goal_id.uuid) == self.tracked_goal_id
                and status.status in terminal
            ):
                self.goal_outcome = terminal[status.status]
                self.tracked_goal_id = None
        if active != self.active_goals:
            self.path_clear = False
            self.path_time = self.command_time = None
            self.goal_started = None
            if active:
                accepted = next(
                    s.goal_info.stamp
                    for s in msg.status_list
                    if bytes(s.goal_info.goal_id.uuid) in active
                )
                stamp = Time.from_msg(accepted)
                self.goal_started = stamp if stamp.nanoseconds > 0 else self.get_clock().now()
            self.publisher.publish(Twist())
        self.active_goals = active

    def map_callback(self, msg):
        self.route_map = msg
        self.path_clear = False
        self.path_time = None

    def serialized_path_callback(self, data):
        try:
            header, valid = read_native_plan(data)
        except (struct.error, RuntimeError, ValueError, OverflowError):
            header, valid = Header(), False
            header.stamp = self.get_clock().now().to_msg()
        self.update_path(header, lambda: valid)

    def path_callback(self, msg):
        def validate():
            if getattr(self, 'native_localization_only', False):
                return valid_native_plan(msg)
            return (msg.header.frame_id == 'map' and self.route_map is not None
                    and path_is_clear(msg.poses, self.route_map, self.footprint,
                                      self.get_parameter('footprint_padding').value))
        self.update_path(msg.header, validate)

    def update_path(self, header, validate):
        if (
            self.recovering
            or self.latched
            or (
                self.resume_after is not None
                and Time.from_msg(header.stamp) <= self.resume_after
            )
        ):
            return
        if self.goal_source == 'nav2' and (
            self.goal_started is None or Time.from_msg(header.stamp) < self.goal_started
        ):
            return
        if self.route_map is not None and Time.from_msg(header.stamp) < Time.from_msg(
            self.route_map.header.stamp
        ):
            return  # Delayed plan for a previous route; never reactivate it.
        if not self.path_clear:
            self.command_time = None  # Require a command received after the new plan.
        self.path_clear = validate()
        self.path_time = Time.from_msg(header.stamp)
        if not self.path_clear and self.goal_is_active():
            self.latched = True
            self.latch_reason = (
                'invalid_nav2_path'
                if getattr(self, 'native_localization_only', False)
                else 'path intersects occupied/unknown/outside route map'
            )
            self.report('stop_latched: ' + self.latch_reason)
            self.ready_pub.publish(Bool(data=False))
            self.publisher.publish(Twist())

    def fresh(self, stamp, timeout, future_tolerance=0.0):
        age = (self.get_clock().now() - Time.from_msg(stamp)).nanoseconds / 1e9
        return -future_tolerance <= age <= timeout

    def health_reason(self):
        runtime = self.runtime_health_reason()
        if not getattr(self, 'coarse_hint_gate_enabled', False):
            return runtime
        self.runtime_safety_reason = runtime
        self.localization_ready_reason = self.coarse_hint_localization_reason()
        return runtime or self.localization_ready_reason

    def externalnav_callback(self, msg):
        """Keep FCU estimator readiness distinct from RTAB localization readiness."""
        self.externalnav_waiting = msg.data == DriveState.WAITING_FOR_REPORT
        self.externalnav_ready = msg.data == DriveState.READY
        self.externalnav_at = time.monotonic()

    def runtime_health_reason(self, *, position_only=False):
        # Allow bounded status delivery jitter independently of VO sample health.
        # An explicit not-ready report still blocks immediately.
        if not position_only and getattr(self, 'require_externalnav', False) and (
            (not self.externalnav_ready and not getattr(self, 'externalnav_waiting', False))
            or time.monotonic() - self.externalnav_at > 2.0
        ):
            return 'external_navigation_not_ready'
        gated = getattr(self, 'coarse_hint_gate_enabled', False)
        native = getattr(self, 'native_localization_only', False)
        if getattr(self, 'strict_tracking_safety', False):
            reason = self.tracking_health_reason()
            if reason:
                return reason
        if (getattr(self, 'resume_active', False) and not self.native_localization_initialized
                and self.resume_distance > self.resume_distance_limit):
            return 'resume_distance_exceeded_without_registration'
        if (
            native
            and not self.native_localization_initialized
            and not getattr(self, 'resume_active', False)
        ):
            return 'waiting_native_localization'
        if (position_only and not native and self.loc is None
                and not getattr(self, 'resume_active', False)):
            return 'waiting_native_localization'
        if getattr(self, 'position_epoch_reason', ''):
            return 'waiting_native_localization_after_'+self.position_epoch_reason
        if gated and self.odom_rejection:
            return self.odom_rejection  # Latest invalid odom cannot authorize movement.
        if self.odom_rejection in ('invalid_odom_frame', 'invalid_odometry_child_frame'):
            return self.odom_rejection  # Do not mask a structural mismatch with cached data.
        for msg, frame in (
            (self.loc, 'map'),
            (self.odom, 'odom'),
        ):
            if (gated or native) and frame == 'map':
                continue  # No second global pose/covariance threshold after verdict.
            if frame == 'map' and msg is None:
                continue  # RTAB's live map->odom TF is checked below on every tick.
            if msg is None:
                return f'waiting_{frame}_localization'
            if msg.header.frame_id != frame:
                return f'invalid_{frame}_frame'
            if frame == 'odom':
                reason = self.odometry_reason(msg)
                if reason:
                    return reason
                continue
            if not valid_estimate(
                msg,
                frame,
                self.get_parameter('maximum_position_variance_m2').value,
                self.get_parameter('maximum_yaw_variance_rad2').value,
            ):
                return f'invalid_{frame}_pose_or_covariance'
        # Establish and sustain readiness with live TF/odometry and Nav2 state.
        # Neither RTAB event topic must have published since this guard started.
        if not self.recent(self.odom_time, self.get_parameter('odometry_timeout_s').value):
            return 'stale_odom_localization'
        if self.tf_parent_conflict:
            return 'conflicting_tf_parent'
        if self.invalid_tf:
            if 'camera_link' in self.invalid_tf_frames:
                return 'invalid_tf_base_link_camera_link'
            return 'invalid_tf_transform'
        try:
            # Static extrinsics have no freshness deadline, but must be connected.
            camera_tf = self.tf_buffer.lookup_transform('base_link', 'camera_link', Time())
            if not valid_transform(camera_tf):
                return 'invalid_tf_base_link_camera_link'
            odom_tf_delay = False
            for parent, child in (('map', 'odom'), ('odom', 'base_link')):
                tf = self.tf_buffer.lookup_transform(parent, child, Time())
                if not valid_transform(tf):
                    return f'invalid_tf_{parent}_{child}'
                # RTAB 0.23.13 broadcasts map->odom independently at 20 Hz,
                # stamped now()+0.1 s, even with an unchanged map correction.
                # This watches that broadcaster, NOT visual registration age.
                # RGB-D odom TF instead carries the image acquisition stamp;
                # its producer's liveness is already checked via /odom receipts.
                if parent == 'map' and not self.fresh(
                    tf.header.stamp, getattr(self, 'map_tf_timeout_s', 2.0), future_tolerance=0.2
                ):
                    return f'stale_tf_{parent}_{child}'
                if parent == 'odom' and (gated or position_only or native):
                    timeout = self.get_parameter(
                        'odometry_timeout_s' if position_only or not gated
                        else 'coarse_hint_runtime_odom_tf_timeout_s').value
                    if not self.fresh(tf.header.stamp, timeout, future_tolerance=0.2):
                        # A tracked frame and its matching TF can arrive late
                        # together. Keep output at zero until both catch up.
                        skew = (Time.from_msg(self.odom.header.stamp)
                                - Time.from_msg(tf.header.stamp)).nanoseconds
                        if (native and getattr(self, 'strict_tracking_safety', False)
                                and abs(skew) <= 200_000_000
                                and self.fresh(tf.header.stamp, timeout + .5)):
                            odom_tf_delay = True
                        else:
                            return 'stale_tf_odom_base_link'
            # Separate latest-edge lookups can succeed without overlapping
            # histories. Require the composed chain used by Nav2 as well.
            if not valid_transform(self.tf_buffer.lookup_transform('map', 'base_link', Time())):
                return 'invalid_tf_map_base_link'
            if odom_tf_delay:
                return 'delayed_tf_odom_base_link'
        except TransformException:
            return 'missing_tf'
        if position_only:
            # Position remains visible while disarmed, paused, blocked or after
            # a goal ends, as long as localization itself is still live.
            return ''
        for name in self.lifecycle_clients:
            state, stamp = self.states.get(name, (None, None))
            if stamp is None or not self.recent(stamp, 1.5):
                return f'stale_lifecycle_{name}'
            if state != 3:
                return f'waiting_active_{name}'
        if gated and self.goal_is_active() and self.path_clear:
            # Loss of an established control stream pauses the subtree. Missing
            # post-recovery plan/command is allowed so the BT can generate them.
            if not self.recent(self.path_time, self.get_parameter('path_timeout_s').value):
                return 'stopped_stale_controller_path'
            if self.command is not None and not all(
                math.isfinite(v) for v in (self.command.linear.x, self.command.angular.z)
            ):
                return 'stopped_invalid_controller_command'
            if self.command_time is not None and not self.recent(self.command_time, 0.3):
                return 'stopped_stale_controller_command'
        if getattr(self, 'externalnav_waiting', False):
            return 'waiting_for_fcu_feedback'
        return ''

    def recent(self, stamp, timeout):
        return (
            stamp is not None
            and 0 <= (self.get_clock().now() - stamp).nanoseconds / 1e9 <= timeout
        )

    def goal_is_active(self):
        if self.goal_source == 'nav2':
            return bool(self.active_goals)
        return self.recent(self.route_time, 0.5)

    def report(self, reason):
        if getattr(self, 'coarse_hint_gate_enabled', False):
            stamp = self.coarse_hint_verified_ready_time
            age = (self.get_clock().now() - stamp).nanoseconds / 1e9 if stamp is not None else None
            localization_reason = self.coarse_hint_localization_reason()
            runtime_reason = self.runtime_safety_reason
            if self.latched:
                runtime_reason = 'stop_latched: ' + self.latch_reason
            status = String(
                data=json.dumps(
                    {
                        'status': reason,
                        'coarse_hint_gate_enabled': True,
                        'coarse_hint_verified_ready': self.coarse_hint_verified_ready,
                        'coarse_hint_verified_ready_age': age,
                        'localization_ready_source': 'coarse_hint_verified_ready',
                        'localization_ready': not localization_reason,
                        'runtime_safety_ready': not runtime_reason and self.runtime_stable,
                        'runtime_safety_reason': runtime_reason
                        or ('' if self.runtime_stable else 'waiting_stable_runtime_safety'),
                        'final_navigation_ready': self.final_navigation_ready and not self.latched,
                        'not_ready_reason': runtime_reason
                        or localization_reason
                        or (
                            '' if self.final_navigation_ready else 'waiting_stable_runtime_safety'
                        ),
                        'recovering': self.recovering,
                        'latched': self.latched,
                    },
                    allow_nan=False,
                )
            )
            self.status_pub.publish(status)
            if reason != self.last_reason:
                self.last_reason = reason
                self.get_logger().info(reason)
            return
        if reason == self.last_reason:
            return
        self.last_reason = reason
        status = String()
        status.data = reason
        self.status_pub.publish(status)
        self.get_logger().info(reason)

    def update_tracking_stop(self, reason, now):
        if not getattr(self, 'strict_tracking_safety', False):
            return
        # A healthy native runtime already checked the entire coordinate chain
        # with the position timeout. A motion error can mask a coordinate error.
        healthy_native = (not reason and getattr(self, 'native_localization_only', False)
                          and not getattr(self, 'coarse_hint_gate_enabled', False))
        tracking_reason = '' if healthy_native else self.tracking_health_reason()
        # A brief receipt gap stops output immediately, but need not cancel a
        # healthy Nav2 goal. Escalate a continuous receipt gap after 0.5 s.
        # Explicit tracking loss has its separate bounded zero-output grace below;
        # invalid data and timestamp/TF failures still latch immediately.
        receipt_gap = reason in RECEIPT_GAPS
        if receipt_gap:
            if getattr(self, 'receipt_gap_since', None) is None:
                self.receipt_gap_since = now
        else:
            self.receipt_gap_since = None
        receipt_gap_persistent = (
            receipt_gap and (now - self.receipt_gap_since).nanoseconds / 1e9 >= 0.5
        )
        # Stop on the first lost frame. Retain the goal for the configured
        # camera or fusion recovery interval, then latch sustained loss.
        if tracking_reason == 'visual_odometry_lost' or reason == 'visual_odometry_lost':
            if getattr(self, 'tracking_loss_since', None) is None:
                self.tracking_loss_since = now
        else:
            self.tracking_loss_since = None
        transient_tracking_loss = (
            reason == 'visual_odometry_lost'
            and (now - self.tracking_loss_since).nanoseconds / 1e9
            < getattr(self, 'tracking_loss_grace_s', 0.0)
        )
        # Motion readiness can fail before it checks TF (for example, FCU is
        # unready). Coordinate continuity must still see a broken map/odom
        # chain; rebroadcasting fresh TF later is not a new localization.
        coordinate_reason = '' if healthy_native else (
            tracking_reason or self.runtime_health_reason(position_only=True))
        coordinate_receipt_gap = coordinate_reason in RECEIPT_GAPS
        coordinate_receipt_persistent = (not coordinate_receipt_gap or not (
            self.recent(self.odom_time, self.get_parameter('odometry_timeout_s').value+.5)
            and self.recent(getattr(self, 'odom_info_time', None),
                            self.get_parameter('odometry_timeout_s').value+.5)))
        coordinate_transient_loss = (
            coordinate_reason == 'visual_odometry_lost'
            and (now-self.tracking_loss_since).nanoseconds/1e9
            < getattr(self, 'tracking_loss_grace_s', 0.0))
        # A verified displayed position also needs continuity protection before
        # the FCU has ever permitted departure. Initial localization waits have
        # no established coordinates to invalidate.
        position_established = (
            self.ever_ready or getattr(self, 'position_was_valid', False))
        coordinate_failure = (
            coordinate_reason in TRACKING_FAILURES
            and coordinate_reason != 'external_navigation_not_ready'
            and coordinate_receipt_persistent
            and not coordinate_transient_loss and position_established)
        if coordinate_failure and not getattr(self, 'position_tracking_fault_active', False):
            self.invalidate_position_epoch(coordinate_reason, now.nanoseconds)
        self.position_tracking_fault_active = coordinate_failure
        if (
            reason in TRACKING_FAILURES
            and (not receipt_gap or receipt_gap_persistent)
            and not transient_tracking_loss
            and self.ever_ready
            and self.goal_is_active()
            and not self.latched
        ):
            self.latched = self.tracking_stop_latched = True
            self.latch_reason = 'tracking loss: ' + reason

    def tick(self):
        reason = self.health_reason()
        now = self.get_clock().now()
        self.update_tracking_stop(reason, now)
        if reason:
            if not getattr(self, 'coarse_hint_gate_enabled', False) or self.runtime_safety_reason:
                self.stable_since = None
            elif self.stable_since is None:
                self.stable_since = now  # Healthy runtime accumulates while verdict is pending.
            if self.ever_ready and (self.goal_source != 'nav2' or not recoverable(reason)):
                self.latched = True
                if not self.latch_reason:
                    self.latch_reason = reason
            if not self.recovering:
                self.recovery_started = now
                self.recovery_cause = reason
            self.recovering = True
            self.path_clear = False
            self.path_time = self.command_time = None
        elif self.stable_since is None:
            self.stable_since = now
        stable = (
            self.stable_since is not None
            and (now - self.stable_since).nanoseconds / 1e9
            >= self.get_parameter('stable_duration_s').value
        )
        self.runtime_stable = stable
        # A completed cancellation plus recovered, stationary tracking permits a
        # NEW goal. Never resume the cancelled goal, switch mode, or clear an
        # operator/structural-error stop. Reuse the explicit recovery checks.
        if (
            getattr(self, 'auto_recover_tracking_stop', False)
            and getattr(self, 'tracking_stop_latched', False)
            and self.goal_source == 'nav2'
            and not reason and stable
        ):
            response = self.acknowledge_tracking_stop(None, Trigger.Response())
            if response.success:
                self.report('tracking_stop_recovered: waiting for a NEW goal')
                return
        ready = not reason and stable and not self.latched
        self.final_navigation_ready = ready
        if ready and self.recovering:
            duration = (now - self.recovery_started).nanoseconds / 1e9
            self.report(f'recovery_completed: {duration:.2f}s; waiting_new_plan')
            self.recovering = False
            self.recovery_started = None
            self.resume_after = now
            self.path_clear = False
            self.path_time = self.command_time = None
        self.ever_ready |= ready
        status = Bool()
        status.data = ready
        self.ready_pub.publish(status)
        moving = ready and self.goal_is_active() and not getattr(self, 'operator_paused', False)
        # Native Nav2 owns the active path, collision checks and replanning.
        # Smac stamps a path BEFORE search: a 9-second search must not produce
        # an already-expired path, nor expire it during the next search. Goal,
        # map and health transitions invalidate path_clear independently.
        native_path = (
            getattr(self, 'native_localization_only', False) and self.goal_source == 'nav2'
        )
        path_ok = self.path_clear and (
            native_path or self.recent(self.path_time, self.get_parameter('path_timeout_s').value)
        )
        output = Twist()
        finite_command = self.command is not None and all(
            math.isfinite(v) for v in (self.command.linear.x, self.command.angular.z)
        )
        if moving and path_ok and self.recent(self.command_time, 0.3):
            if finite_command:
                # Collision Monitor must predict the feasible vehicle arc,
                # not a tighter RPP correction that the downstream adapter clips.
                output.linear.x, output.angular.z = bounded_motion(
                    self.command.linear.x, self.command.angular.z, MAXIMUM_FORWARD_SPEED, 1.7,
                    self.get_parameter('maximum_reverse_speed_m_s').value,
                )
        budget = getattr(self, 'reverse_budget', None)
        scale = budget.scale(output.linear.x) if budget is not None else 1.0
        output.linear.x *= scale
        output.angular.z *= scale
        self.publisher.publish(output)
        stop_status = Bool()
        stop_status.data = self.latched
        self.stop_latched_pub.publish(stop_status)
        if self.latched:
            suffix = (
                '; acknowledge_tracking_stop required after recovery'
                if getattr(self, 'tracking_stop_latched', False)
                else '; operator restart required'
            )
            self.report('stop_latched: ' + self.latch_reason + suffix)
        elif not ready:
            prefix = 'recovering_localization: ' if self.recovering else ''
            if getattr(self, 'coarse_hint_gate_enabled', False):
                self.report(
                    prefix
                    + (
                        self.runtime_safety_reason
                        or self.localization_ready_reason
                        or 'waiting_stable_runtime_safety'
                    )
                )
            else:
                self.report(prefix + (reason or 'waiting_stable_localization'))
        elif not moving:
            self.report(
                'ready_goal_' + self.goal_outcome
                if self.goal_outcome
                else 'ready_waiting_goal_or_completion'
            )
        elif not path_ok:
            self.report('stopped_waiting_valid_path')
        elif not self.recent(self.command_time, 0.3):
            self.report('stopped_stale_controller_command')
        elif not finite_command:
            self.report('stopped_invalid_controller_command')
        elif scale == 0.:
            self.report('stopped_reverse_distance_limit')
        elif self.odom_rejection:
            self.report('driving_discarded_odom: ' + self.odom_rejection)
        else:
            self.report('driving')


def main(args=None):
    rclpy.init(args=args)
    node = LocalizationGuard()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError:
        # Humble can race taking a message against context shutdown. Do not
        # suppress a runtime failure while the ROS context is still active.
        if rclpy.ok():
            raise
    finally:
        writer = getattr(node, 'last_localization_writer', None)
        if writer is not None:
            writer.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
