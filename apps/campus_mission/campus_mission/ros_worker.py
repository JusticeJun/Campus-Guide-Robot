"""ROS actions and explicit operator startup, never direct velocity or PWM."""
import base64
from collections import deque
import concurrent.futures
import hashlib
import io
import json
import math
import threading
import time
import uuid
from .observation_tree import observation_tree
from .stationary import StationaryDetector
from .vehicle_authority import VehicleAuthority, rover_mode
from .location_readiness import finite_pose, localization_pose_reason
from .tracking_display import tracking_display
from .scan_overlay import recent_overlay


class _PlanWaitTimeout(RuntimeError):
    pass


class StartupCameraTracking:
    """Only consecutive, current VO frames can establish a startup failure."""

    def __init__(self):
        self.last_stamp = None
        self.failed_since = None

    def observe(self, stamp, now, lost, inliers):
        if not -.1 <= now-stamp <= 1.5 or (self.last_stamp is not None and stamp <= self.last_stamp):
            return
        if self.last_stamp is None or stamp-self.last_stamp > 1.5:
            self.failed_since = None
        self.last_stamp = stamp
        if not lost and inliers > 0:
            self.failed_since = None
        elif self.failed_since is None:
            self.failed_since = stamp

    def failed(self, now):
        return (self.failed_since is not None and -.1 <= now-self.last_stamp <= 1.5
                and self.last_stamp-self.failed_since >= 20.)


def camera_restart_allowed(state):
    fcu = state.get('fcu') or {}
    return bool(state.get('startup_camera_failed') and state.get('localization_session_id')
                and not state.get('ready') and not state.get('pose_valid')
                and state.get('stationary') is True and state.get('map_match')
                and fcu.get('connected') and fcu.get('armed') is False
                and state.get('external_goal') is False and not state.get('goal_id')
                and state.get('navigation') not in (None, 'unknown', 'accepting', 'executing', 'canceling'))


class _PlanRequest:
    """Wake the planning worker on either an action response or cancellation."""

    def __init__(self):
        self.condition = threading.Condition()
        self.cancelled = False

    def cancel(self):
        with self.condition:
            self.cancelled = True
            self.condition.notify_all()

    def wait(self, future, timeout, running):
        def completed(_):
            with self.condition:
                self.condition.notify_all()

        future.add_done_callback(completed)
        deadline = time.monotonic() + timeout
        with self.condition:
            while not self.cancelled and running.is_set():
                if future.done():
                    return future.result()
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise _PlanWaitTimeout('경로 계산 응답 시간이 초과되었습니다.')
                # Also observe a disconnected bridge when no action replies.
                self.condition.wait(min(.1, remaining))
        raise RuntimeError('경로 계산이 취소되었습니다.')


def run_worker(pipe, config):
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import OccupancyGrid, Path as RosPath, Odometry
    from sensor_msgs.msg import Image as RosImage, CompressedImage, LaserScan
    from rover_navigation.resume_state import scan_signature
    from std_msgs.msg import Bool, String
    from std_srvs.srv import Empty, SetBool, Trigger
    from rtabmap_msgs.msg import OdomInfo
    from action_msgs.msg import GoalStatusArray
    from action_msgs.srv import CancelGoal
    from nav2_msgs.srv import GetCostmap
    from nav2_msgs.action import NavigateToPose, NavigateThroughPoses, ComputePathToPose
    from rcl_interfaces.srv import GetParameters
    from mavros_msgs.msg import State, StatusText, HomePosition, Mavlink
    from mavros_msgs.srv import CommandBool, SetMode, CommandHome, CommandLong
    from mavros import mavlink
    from pymavlink.dialects.v20 import ardupilotmega as dialect
    from unique_identifier_msgs.msg import UUID
    from tf2_ros import Buffer, TransformListener
    from tf2_geometry_msgs import do_transform_pose
    from PIL import Image
    from .catalog import Catalog

    send_lock = threading.Lock()
    running = threading.Event()
    running.set()

    def send(data):
        with send_lock:
            try:
                pipe.send(data)
            except (BrokenPipeError, EOFError, OSError):
                running.clear()

    planning_request = threading.local()

    def wait(future, timeout=120):
        event = threading.Event()
        future.add_done_callback(lambda _: event.set())
        if not event.wait(timeout):
            raise RuntimeError('ROS 응답 대기시간 초과. 서버 상태를 확인하세요.')
        return future.result()

    def wait_plan(future, timeout):
        return planning_request.current.wait(future, timeout, running)

    def yaw(q):
        return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))

    def pose_dict(p):
        return {'x': p.position.x, 'y': p.position.y, 'yaw': yaw(p.orientation)}

    class Worker(Node):
        def __init__(self):
            super().__init__('campus_mission_bridge')
            self.catalog = Catalog(config['map_yaml'], config['places_file'], render_assets=False)
            self.buffer = Buffer()
            self.listener = TransformListener(self.buffer, self)
            self.nav = ActionClient(self, NavigateToPose, '/navigate_to_pose')
            self.nav_through = ActionClient(self, NavigateThroughPoses, '/navigate_through_poses')
            self.active_by_action = {}
            self.global_costmap = self.create_client(GetCostmap, '/global_costmap/get_costmap')
            self.planner = ActionClient(self, ComputePathToPose, '/compute_path_to_pose')
            self.goal = None
            self.goal_id = None
            self.nav_state = 'idle'
            self.distance = None
            self.active_ids = set()
            self.ready = False
            self.ready_at = 0.
            self.reason = '주행 상태 수신 대기'
            self.external_navigation = {}
            self.external_at = 0.
            self.fusion_status = {}
            self.fusion_at = 0.
            self.localization_state = {}
            self.localization_state_at = 0.
            self.camera_tracking = StartupCameraTracking()
            self.camera_reset_session = None
            self.position_disputed_ns = 0
            self.position_disputed_session = None
            self.canceled_preparations = set()
            self.arm_attempts = set()
            self.vehicle_authority = VehicleAuthority()
            self.preparation_revisions = {}
            self.preparation_lock = threading.Lock()
            self.fcu = None
            self.fcu_at = 0.
            self.prearm_reason = ''
            self.prearm_at = 0.
            self.home_at = 0.
            self.ekf_origin = None
            self.origin_at = 0.
            self.origin_decoder = dialect.MAVLink(None)
            self.map_match = False
            self.map_received = False
            self.path = []
            self.path_at = 0.
            self.path_goal_id = None
            self.path_reason = 'waiting_path'
            self.tracking_sample = None
            self.tracking_pending = None
            self.tracking_at = 0.
            self.goal_started_ns = 0
            self.goal_targets = []
            self.odom_at = 0.
            self.odom_stamp = None
            self.odom_valid = False
            self.nav_feedback = {}
            self.raw_image = None
            self.image_frame = (None,0.)
            self.image_at = 0.
            self.preview_cache = None
            self.preview_at = 0.
            self.standstill = StationaryDetector()
            self.resume_scan = None
            self.display_scans = deque(maxlen=10)
            self.scan_overlay = {}
            self.resume_scan_at = 0.
            self.motion_pause_type = SetBool
            self.motion_pause = self.create_client(SetBool, '/navigation/set_motion_paused')
            self.nav_lock = threading.Lock()
            self.vehicle_lock = threading.Lock()
            self.cancel_requested = False
            self.canceled_ids = set()
            self.paused_ids = set()
            transient = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(OccupancyGrid, '/map', self.on_map, transient)
            self.create_subscription(Bool, '/navigation/ready', self.on_ready, 1)
            self.create_subscription(String, '/navigation/status', self.on_reason, transient)
            self.create_subscription(String, '/navigation/localization_state', self.on_localization_state, transient)
            self.create_subscription(String, '/external_navigation/status', self.on_external, 1)
            self.create_subscription(String, '/localization/fusion_status', self.on_fusion, transient)
            self.create_subscription(OdomInfo, '/vo/odom_info_lite', self.on_camera_tracking,
                                     qos_profile_sensor_data)
            self.create_subscription(State, '/mavros/state', self.on_fcu, 1)
            self.create_subscription(StatusText, '/mavros/statustext/recv', self.on_statustext, qos_profile_sensor_data)
            self.create_subscription(HomePosition, '/mavros/home_position/home', self.on_home, transient)
            self.create_subscription(Mavlink, '/uas1/mavlink_source', self.on_origin, qos_profile_sensor_data)
            self.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status', lambda msg:self.on_goals(msg,'pose'), transient)
            self.create_subscription(GoalStatusArray, '/navigate_through_poses/_action/status', lambda msg:self.on_goals(msg,'through'), transient)
            self.create_subscription(RosPath, '/plan', self.on_path, 1)
            # This is the controller's pruned, transformed path, rather than a
            # planner candidate that the BT may decide not to follow.
            self.create_subscription(RosPath, '/received_global_plan', self.on_tracking_path,
                                     qos_profile_sensor_data)
            self.create_subscription(Odometry, config['odom_topic'], self.on_odom, qos_profile_sensor_data)
            self.create_subscription(LaserScan, '/scan_front', self.on_resume_scan, qos_profile_sensor_data)
            compressed = config.get('image_transport', 'raw') == 'compressed'
            self.create_subscription(CompressedImage if compressed else RosImage,
                                     config['image_topic'] + ('/compressed' if compressed else ''),
                                     self.on_image, qos_profile_sensor_data)
            self.create_timer(.5, lambda: send({'state': self.status()}))

        def on_map(self, msg):
            self.map_received = True
            m, c = msg.info, self.catalog
            self.map_match = (msg.header.frame_id == 'map' and m.width == c.width and m.height == c.height
                              and abs(m.resolution-c.resolution) < 1e-6
                              and abs(m.origin.position.x-c.origin[0]) < 1e-4
                              and abs(m.origin.position.y-c.origin[1]) < 1e-4
                              and abs(yaw(m.origin.orientation)-c.origin[2]) < 1e-4
                              and hashlib.sha256(msg.data.tobytes()).hexdigest() == c.grid_hash)

        def on_ready(self, msg):
            self.ready, self.ready_at = msg.data, time.monotonic()

        def on_reason(self, msg):
            self.reason = msg.data

        def on_external(self, msg):
            try:
                value = json.loads(msg.data)
                if isinstance(value, dict):
                    self.external_navigation, self.external_at = value, time.monotonic()
            except (ValueError, TypeError):
                pass

        def on_localization_state(self, msg):
            try:
                value = json.loads(msg.data)
                if isinstance(value, dict):
                    if value.get('session_id') != self.localization_state.get('session_id'):
                        self.camera_tracking = StartupCameraTracking()
                        self.path, self.path_goal_id, self.path_at = [], None, 0.
                        self.tracking_sample = None
                        self.tracking_pending = None
                        self.tracking_at = 0.
                    self.localization_state, self.localization_state_at = value, time.monotonic()
            except (ValueError, TypeError):
                pass

        def on_camera_tracking(self, msg):
            if not self.localization_state.get('native_registration_initialized'):
                stamp = msg.header.stamp
                self.camera_tracking.observe(stamp.sec+stamp.nanosec*1e-9,
                    self.get_clock().now().nanoseconds*1e-9, msg.lost, msg.inliers)

        def on_fusion(self, msg):
            try:
                value = json.loads(msg.data)
                if isinstance(value, dict):
                    self.fusion_status, self.fusion_at = value, time.monotonic()
            except (ValueError, TypeError):
                pass

        def on_fcu(self, msg):
            with self.vehicle_authority.lock:
                if not msg.connected:
                    self.home_at = self.origin_at = 0.
                    self.ekf_origin = None
                self.fcu = {'armed': msg.armed, 'mode': rover_mode(msg.mode),
                            'raw_mode': msg.mode, 'connected': msg.connected}
                self.fcu_at = time.monotonic()
                self.vehicle_authority.observe(self.fcu)

        def on_statustext(self, msg):
            if msg.text.startswith(('PreArm:', 'Arm:')):
                self.prearm_reason, self.prearm_at = msg.text[:240], time.monotonic()

        def on_home(self, msg):
            if (all(math.isfinite(v) for v in (msg.geo.latitude, msg.geo.longitude, msg.geo.altitude))
                    and -90 <= msg.geo.latitude <= 90 and -180 <= msg.geo.longitude <= 180):
                self.home_at = time.monotonic()

        def on_origin(self, msg):
            if (msg.sysid, msg.compid, msg.msgid, msg.framing_status) != (1, 1, 49, Mavlink.FRAMING_OK):
                return
            try:
                origin = self.origin_decoder.parse_char(mavlink.convert_to_bytes(msg))
            except (ValueError, dialect.MAVError):
                return
            if origin is not None and origin.get_type() == 'GPS_GLOBAL_ORIGIN':
                # Both MAVLink origin and DO_SET_HOME use AMSL. The MAVROS
                # geographic topic converts altitude to ellipsoid height.
                self.ekf_origin = (origin.latitude / 1e7, origin.longitude / 1e7,
                                   origin.altitude / 1000.)
                self.origin_at = time.monotonic()

        def on_goals(self, msg, source='pose'):
            self.active_by_action[source] = {bytes(s.goal_info.goal_id.uuid).hex() for s in msg.status_list if s.status in (1, 2, 3)}
            self.active_ids = set().union(*self.active_by_action.values())

        def on_path(self, msg):
            if msg.header.frame_id == 'map':
                owner = self.path_owner()
                stamp_ns = msg.header.stamp.sec*1_000_000_000+msg.header.stamp.nanosec
                age = (self.get_clock().now().nanoseconds-stamp_ns)/1e9
                if not owner or not -.2 <= age <= 3.:
                    return
                if owner == self.goal_id and stamp_ns < self.goal_started_ns:
                    return  # A delayed plan from the preceding goal is not this goal's path.
                step = max(1, len(msg.poses)//600)
                path = [pose_dict(p.pose) for p in msg.poses[::step]]
                if msg.poses and (len(msg.poses)-1) % step:
                    path.append(pose_dict(msg.poses[-1].pose))
                if owner == self.goal_id and path:
                    # GuardedHybrid's endpoint tolerance is 1 m, plus grid
                    # quantization; requiring 0.5 m discards valid plans.
                    if not any(math.hypot(path[-1]['x']-p['x'], path[-1]['y']-p['y']) <= 1.+self.catalog.resolution*math.sqrt(2)
                               for p in self.goal_targets):
                        self.path_reason = 'goal_mismatch'
                        return
                    try:
                        current = self.current_pose()
                    except Exception:
                        self.path_reason = 'path_start_tf_unavailable'
                        return
                    if math.hypot(path[0]['x']-current['x'], path[0]['y']-current['y']) > 2.:
                        self.path_reason = 'path_start_mismatch'
                        return
                self.path = path if all(finite_pose(p) for p in path) else []
                self.path_goal_id = owner
                self.path_at = time.monotonic()
                self.path_reason = 'planner_candidate' if self.path else 'empty_path'

        def on_tracking_path(self, msg):
            self.tracking_pending = msg
            self.update_tracking_path()

        def update_tracking_path(self):
            msg = self.tracking_pending
            if msg is None:
                return
            now = time.monotonic()
            owner = self.path_owner()
            session = self.localization_state.get('session_id')
            stamp_ns = msg.header.stamp.sec*1_000_000_000+msg.header.stamp.nanosec
            age = (self.get_clock().now().nanoseconds-stamp_ns)/1e9
            if (now-self.tracking_at < .5 or not owner or not session
                    or (owner == self.goal_id and self.nav_state != 'executing')
                    or stamp_ns <= 0
                    or not -.2 <= age <= 1.
                    or (owner == self.goal_id and stamp_ns < self.goal_started_ns)
                    or msg.header.frame_id not in ('base_link', 'map')):
                return
            try:
                transform = None if msg.header.frame_id == 'map' else self.buffer.lookup_transform(
                    'map', msg.header.frame_id, rclpy.time.Time.from_msg(msg.header.stamp))
                path = [pose_dict(do_transform_pose(p.pose, transform) if transform else p.pose)
                        for p in msg.poses]
            except Exception:
                return  # Retry the latest sample after TF arrives; never substitute a newer TF.
            if owner != self.path_owner() or session != self.localization_state.get('session_id'):
                return
            if not path:
                self.tracking_sample = self.tracking_pending = None
                return
            sample = {'path': path, 'goal_id': owner, 'session_id': session,
                      'stamp_ns': stamp_ns, 'received_at': now}
            if tracking_display(sample, owner=owner, session=session,
                                ros_now_ns=self.get_clock().now().nanoseconds, now=now)['tracking_path']:
                self.tracking_sample, self.tracking_at = sample, now
                if self.tracking_pending is msg:
                    self.tracking_pending = None

        def path_owner(self):
            if self.goal_id and self.nav_state in ('accepting', 'executing', 'canceling'):
                return self.goal_id
            return next(iter(self.active_ids)) if len(self.active_ids) == 1 else None

        def on_image(self, msg):
            self.raw_image, self.image_at = msg, time.monotonic()
            self.image_frame = (msg,self.image_at)

        def on_odom(self, msg):
            now = time.monotonic()
            stamp = msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
            age = self.get_clock().now().nanoseconds/1e9-stamp
            t = msg.twist.twist
            p = msg.pose.pose
            self.odom_at, self.odom_stamp = now, stamp
            self.odom_valid = (msg.header.frame_id == 'odom' and msg.child_frame_id == 'base_link'
                and all(math.isfinite(v) for v in (p.position.x, p.position.y, p.position.z,
                    p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w,
                    t.linear.x, t.linear.y, t.angular.z, *msg.pose.covariance)))
            self.standstill.update(now, stamp, age, math.hypot(t.linear.x, t.linear.y),
                                  t.angular.z, p.position.x, p.position.y, yaw(p.orientation))

        def on_resume_scan(self, msg):
            self.display_scans.append(msg)
            age = self.get_clock().now().nanoseconds/1e9 - (msg.header.stamp.sec+msg.header.stamp.nanosec/1e9)
            self.resume_scan = scan_signature(msg) if 0 <= age <= .5 else None
            self.resume_scan_at = time.monotonic()

        def front_overlay(self):
            self.scan_overlay = recent_overlay(self.display_scans, self.buffer,
                                               self.get_clock().now().nanoseconds, self.scan_overlay)
            return self.scan_overlay

        def current_pose(self, stamp=None):
            t = self.buffer.lookup_transform('map', 'base_link', rclpy.time.Time.from_msg(stamp) if stamp else rclpy.time.Time())
            age = self.get_clock().now().nanoseconds/1e9 - (t.header.stamp.sec+t.header.stamp.nanosec/1e9)
            if not math.isfinite(age) or age > (3. if stamp else 1.) or age < -.2:
                raise RuntimeError('현재 위치 TF가 오래되었습니다.')
            pose = {'x': t.transform.translation.x, 'y': t.transform.translation.y,
                    'yaw': yaw(t.transform.rotation)}
            if not finite_pose(pose):
                raise RuntimeError('현재 위치 TF가 올바르지 않습니다.')
            return pose

        def status(self):
            self.update_tracking_path()
            now = time.monotonic()
            # A stopped MAVROS publisher sends no final disconnected message.
            # Expire its authority before a NEW preparation captures revision;
            # otherwise MAVROS's initial disconnected sample on the next start
            # cancels that new request as if the operator had intervened.
            with self.vehicle_authority.lock:
                if now-self.fcu_at >= 5.:
                    self.vehicle_authority.observe({'connected': False})
                fcu = self.fcu if now-self.fcu_at < 5. else None
                revision = self.vehicle_authority.revision
                control_event = self.vehicle_authority.last_change
            try:
                pose = self.current_pose()
                loc = self.localization_state
                ros_now = self.get_clock().now().nanoseconds/1e9
                loc_stamp = loc.get('stamp_ns')
                pose_reason = localization_pose_reason(pose, pose_age=0.,
                    odom_age=ros_now-self.odom_stamp if self.odom_valid and self.odom_stamp is not None else None,
                    odom_received_age=now-self.odom_at if self.odom_at else None,
                    localization=loc, localization_age=now-self.localization_state_at,
                    localization_stamp_age=ros_now-loc_stamp/1e9 if isinstance(loc_stamp, (int, float)) else None)
                if not self.map_match:
                    pose_reason = 'map_mismatch'
                if self.position_disputed_ns:
                    registration = loc.get('last_registration_stamp_ns') or 0
                    if (loc.get('session_id') != self.position_disputed_session
                            or registration > self.position_disputed_ns):
                        self.position_disputed_ns = 0
                    else:
                        pose_reason = 'operator_reported_position_mismatch'
                if pose_reason:
                    pose = None
            except Exception as error:
                pose = None
                pose_reason = str(error)
            path_visible = pose is not None and self.path_goal_id == self.path_owner()
            tracking = tracking_display(self.tracking_sample,
                owner=self.path_owner() if pose is not None else None,
                session=self.localization_state.get('session_id'),
                ros_now_ns=self.get_clock().now().nanoseconds, now=now,
                goal_started_ns=self.goal_started_ns if self.path_owner() == self.goal_id else 0)
            return {'status_monotonic': now, 'connected': True, 'control_revision': revision, 'control_event': control_event,
                    'ready': self.ready and now-self.ready_at < 5.,
                    'map_match': self.map_match, 'map_received': self.map_received,
                    'pose': pose, 'pose_valid': pose is not None, 'pose_reason': pose_reason,
                    'front_scan': self.front_overlay() if pose else None,
                    'localization_session_id': self.localization_state.get('session_id'),
                    'waiting_first_map_frame': (
                        now-self.localization_state_at < 2.
                        and self.localization_state.get('native_registration_initialized') is False
                        and self.localization_state.get('restored') is False
                        and self.localization_state.get('latest_processing_delay_s') is None),
                    'startup_camera_failed': (
                        now-self.localization_state_at < 2.
                        and self.localization_state.get('native_registration_initialized') is False
                        and self.localization_state.get('restored') is False
                        and self.camera_tracking.failed(self.get_clock().now().nanoseconds*1e-9)),
                    'reason': self.reason,
                    'stationary': self.standstill.ready(now),
                    'fcu': fcu,
                    'prearm_reason': self.prearm_reason if now-self.prearm_at < 10 else '',
                    'prearm_age': now-self.prearm_at if self.prearm_at else None,
                    'navigation': self.nav_state, 'goal_id': self.goal_id,
                    'external_goal': bool(self.active_ids-{self.goal_id}),
                    'distance_remaining': self.distance, 'path': self.path if path_visible else [],
                    'path_goal_id': self.path_goal_id if path_visible else None,
                    'nav_feedback': self.nav_feedback,
                    'path_age': now-self.path_at if self.path_at else None,
                    'path_reason': self.path_reason, **tracking,
                    'external_navigation': {**self.external_navigation, 'fresh': bool(self.external_at and now-self.external_at < 5)},
                    'fusion_status': {**self.fusion_status, 'fresh': bool(self.fusion_at and now-self.fusion_at < 3)},
                    'camera_age': now-self.image_at if self.image_at else None}

        def stamped(self, p):
            result = PoseStamped()
            result.header.frame_id = 'map'
            result.header.stamp = self.get_clock().now().to_msg()
            result.pose.position.x, result.pose.position.y = float(p['x']), float(p['y'])
            result.pose.orientation.z = math.sin(p['yaw']/2)
            result.pose.orientation.w = math.cos(p['yaw']/2)
            return result

        def check_start(self, s=None):
            s = self.status() if s is None else s
            if not s['map_match']:
                raise RuntimeError('실행 중인 /map과 선택한 장소 지도가 일치하지 않습니다.')
            if not s['ready'] or not s['pose']:
                raise RuntimeError('현재 주행 준비 상태가 아닙니다. 기존 navigation 상태를 확인하세요.')
            if s['external_goal']:
                raise RuntimeError('RViz 또는 다른 클라이언트의 Goal이 실행 중입니다.')

        def observation_tree(self, through=False, transit_suffix=None, precise_transit=False):
            # Keep the actual loaded BT (including guard/replanning), change only
            # this mission's goal checker; never modify global tolerances in flight.
            def parameters(node, names):
                client = self.create_client(GetParameters, node+'/get_parameters')
                try:
                    if not client.wait_for_service(timeout_sec=3.):
                        raise RuntimeError('Nav2 파라미터 서비스가 없습니다.')
                    request = GetParameters.Request(names=names)
                    return wait(client.call_async(request), 8).values
                finally:
                    self.destroy_client(client)
            plugins = parameters('/controller_server', ['goal_checker_plugins'])[0].string_array_value
            if 'observation_goal_checker' not in plugins:
                raise RuntimeError('관찰용 Goal Checker를 적용하려면 navigation을 새 빌드로 재시작하세요.')
            source = parameters('/bt_navigator', ['default_nav_through_poses_bt_xml' if through else 'default_nav_to_pose_bt_xml'])[0].string_value
            return observation_tree(source, config['data_dir'], through=through,
                                    transit_suffix=transit_suffix, precise_transit=precise_transit)

        def vehicle_service(self, kind, name, request, request_id=None):
            client = self.create_client(kind, name)
            try:
                if not client.wait_for_service(timeout_sec=3.):
                    raise RuntimeError('MAVROS 서비스가 없습니다: '+name)
                with self.vehicle_authority.lock:
                    self.check_preparation(request_id)
                    future = client.call_async(request)
                return wait(future, 8)
            finally:
                self.destroy_client(client)

        def wait_vehicle(self, predicate, message, seconds=8, request_id=None):
            deadline = time.monotonic()+seconds
            while time.monotonic() < deadline:
                self.check_preparation(request_id)
                s = self.status()
                if s.get('fcu') and s['fcu']['connected'] and predicate(s):
                    return s
                time.sleep(.1)
            raise RuntimeError(message)

        def control_vehicle(self, arm, request_id=None):
            if not config.get('service_controls'):
                raise RuntimeError('웹 차량 준비 기능이 활성화되지 않았습니다.')
            with self.vehicle_lock:
                if request_id:
                    self.preparation_revisions.setdefault(request_id, self.vehicle_authority.revision)
                self.check_preparation(request_id)
                s = self.status()
                if s['external_goal'] or s['navigation'] in ('accepting','executing','canceling'):
                    if arm:
                        raise RuntimeError('먼저 현재 Goal을 취소하세요.')
                    # Explicit operator disarm also stops a Goal left by a
                    # previous web process or RViz; boot never calls this.
                    self.vehicle_service(CancelGoal, '/navigate_to_pose/_action/cancel_goal', CancelGoal.Request())
                    self.vehicle_service(CancelGoal, '/navigate_through_poses/_action/cancel_goal', CancelGoal.Request())
                    self.wait_vehicle(lambda x:not x['external_goal'] and x['navigation'] not in
                                      ('accepting','executing','canceling'), 'Nav2 취소 완료를 확인하지 못했습니다.')
                if not s['fcu'] or not s['fcu']['connected']:
                    raise RuntimeError('Pixhawk 연결을 확인하세요.')
                if arm:
                    self.check_start()
                    if s['fcu']['armed'] and s['fcu']['mode'] == 'GUIDED':
                        return s['fcu']  # Already prepared; no new mode/arm request.
                    if not s['stationary']:
                        raise RuntimeError('차량 정지 확인을 기다려 주세요.')
                    if not s['fcu']['armed']:
                        self.ensure_home(request_id)
                mode = 'GUIDED' if arm else 'HOLD'
                if s['fcu']['mode'] != mode:
                    self.check_preparation(request_id)
                    revision = self.preparation_revisions.get(request_id, self.vehicle_authority.revision)
                    with self.vehicle_authority.expect(revision, mode=mode):
                        response = self.vehicle_service(SetMode, '/mavros/set_mode', SetMode.Request(custom_mode=mode), request_id)
                        if not response.mode_sent:
                            raise RuntimeError(mode+' 모드 요청이 거절됐습니다. FCU 상태를 확인하세요.')
                        self.wait_vehicle(lambda x:x['fcu']['mode']==mode, mode+' 전환이 확인되지 않았습니다.', request_id=request_id)
                current = self.status()['fcu']
                if not arm and current and not current['armed']:
                    return current
                # HOLD acknowledgement precedes disarm. Bad odometry must not
                # prevent removing propulsion power during fault recovery.
                if arm:
                    self.wait_vehicle(lambda x:x['stationary'], '정지 확인이 되지 않아 시동 상태를 바꾸지 않았습니다.', request_id=request_id)
                    self.check_start()
                    if not running.is_set():
                        raise RuntimeError('웹 연결이 종료되어 시동 요청을 중단했습니다.')
                current = self.status()['fcu']
                if current and current['armed'] == arm:
                    return current
                # Cancellation and dispatch share a lock: a canceled queued
                # request cannot arm later. A sent arm is rolled back by cancel.
                revision = self.preparation_revisions.get(request_id, self.vehicle_authority.revision)
                with self.vehicle_authority.expect(revision, armed=arm):
                    with self.preparation_lock:
                        self.check_preparation(request_id)
                        if arm and request_id:
                            self.arm_attempts.add(request_id)
                        response = self.vehicle_service(CommandBool, '/mavros/cmd/arming', CommandBool.Request(value=arm), request_id)
                    if not response.success:
                        reason = self.status().get('prearm_reason') or 'PreArm 메시지를 확인하세요.'
                        raise RuntimeError('FCU가 시동 요청을 거절했습니다 (result='+str(response.result)+'). '+reason)
                    return self.wait_vehicle(lambda x:x['fcu']['armed']==arm and x['fcu']['mode']==mode,
                                             'FCU 시동 상태 변경을 확인하지 못했습니다.', request_id=request_id)['fcu']

        def ensure_home(self, request_id):
            # Query the FCU again so a retained message from a previous boot
            # cannot authorize arming with a missing home.
            requested_at = time.monotonic()
            self.vehicle_service(CommandLong, '/mavros/cmd/command',
                                 CommandLong.Request(command=512, param1=242.), request_id)
            deadline = time.monotonic() + 1.
            while self.home_at < requested_at and time.monotonic() < deadline:
                self.check_preparation(request_id)
                time.sleep(.05)
            if self.home_at >= requested_at:
                return
            self.check_home_update(request_id)
            set_at = time.monotonic()
            response = self.vehicle_service(CommandHome, '/mavros/cmd/set_home',
                                           CommandHome.Request(current_gps=True), request_id)
            if not response.success:
                # This rover uses local ExternalNav and a stored geographic
                # datum. Without an absolute EKF fix, current-location home can
                # fail even with a valid EKF origin. Use that confirmed datum.
                origin_requested_at = time.monotonic()
                self.vehicle_service(CommandLong, '/mavros/cmd/command',
                                     CommandLong.Request(command=512, param1=49.), request_id)
                self.wait_vehicle(lambda s:self.origin_at >= origin_requested_at,
                                  'FCU의 EKF 기준점을 수신하지 못했습니다.', request_id=request_id)
                coords = self.ekf_origin
                if (not all(math.isfinite(v) for v in coords)
                        or not -90 <= coords[0] <= 90 or not -180 <= coords[1] <= 180
                        or coords[:2] == (0., 0.)):
                    raise RuntimeError('FCU의 EKF 기준점 좌표가 유효하지 않습니다.')
                self.check_home_update(request_id)
                set_at = time.monotonic()
                response = self.vehicle_service(
                    CommandHome, '/mavros/cmd/set_home',
                    CommandHome.Request(current_gps=False, latitude=coords[0],
                                        longitude=coords[1], altitude=coords[2]), request_id)
            if not response.success:
                raise RuntimeError('FCU Home 설정이 거절됐습니다 (result=' + str(response.result) + ').')
            self.wait_vehicle(lambda s:self.home_at >= set_at,
                              'FCU Home 설정 후 확인 응답이 없습니다.', request_id=request_id)

        def check_home_update(self, request_id):
            self.check_preparation(request_id)
            self.check_start()
            self.wait_vehicle(lambda s:s['stationary'] and not s['fcu']['armed'],
                              'Home 설정에 필요한 정지·시동 해제를 확인하지 못했습니다.',
                              request_id=request_id)

        def check_preparation(self, request_id):
            if request_id in self.preparation_revisions:
                self.vehicle_authority.check(self.preparation_revisions[request_id])
            if request_id in self.canceled_preparations:
                raise RuntimeError('사용자가 주행 준비를 취소했습니다.')

        def cancel_preparation(self, request_id):
            with self.preparation_lock:
                self.canceled_preparations.add(request_id)
            # Barrier against an already running/queued arming RPC. Only undo
            # an arm attempted by this request; preserve a preexisting arm.
            with self.vehicle_lock:
                undo_arm = (request_id in self.arm_attempts and
                            self.preparation_revisions.get(request_id, self.vehicle_authority.revision)
                            == self.vehicle_authority.revision)
            if undo_arm:
                rollback_id = uuid.uuid4().hex
                self.preparation_revisions[rollback_id] = self.preparation_revisions[request_id]
                result = self.control_vehicle(False, rollback_id)
                self.arm_attempts.discard(request_id)
                return result
            return self.status().get('fcu') or {}

        def execute(self, op, args):
            if args.get('request_id') and 'control_revision' in args and op != 'cancel_prepare_vehicle':
                self.preparation_revisions.setdefault(args['request_id'], args['control_revision'])
                self.check_preparation(args['request_id'])
            if op == 'runtime':
                return {'nodes':[ns.rstrip('/')+'/'+name for name, ns in self.get_node_names_and_namespaces()]}
            if op == 'prepare_vehicle':
                return self.control_vehicle(True, args.get('request_id'))
            if op == 'cancel_prepare_vehicle':
                return self.cancel_preparation(args['request_id'])
            if op == 'disarm_vehicle':
                return self.control_vehicle(False, args.get('request_id'))
            if op == 'expect_navigation_restart':
                with self.vehicle_lock:
                    self.check_preparation(args.get('request_id'))
                    s = self.status()
                    if (not (s.get('fcu') or {}).get('connected') or s['fcu']['armed']
                            or s['external_goal'] or s['navigation'] in ('accepting', 'executing', 'canceling')):
                        raise RuntimeError('주행 재시작은 Goal 종료·시동 해제 확인 후 가능합니다.')
                    self.vehicle_authority.expect_reconnect(args['control_revision'])
                    return {'success': True}
            if op == 'recover_startup_camera':
                if not config.get('service_controls') or not args.get('request_id'):
                    raise RuntimeError('주행 준비 요청이 있어야 카메라를 복구할 수 있습니다.')
                client = self.create_client(Empty, '/camera/camera/hw_reset')
                try:
                    if not client.wait_for_service(timeout_sec=2.):
                        raise RuntimeError('카메라 재연결 서비스를 찾지 못했습니다.')
                    with self.vehicle_lock, self.vehicle_authority.lock, self.preparation_lock:
                        self.check_preparation(args['request_id'])
                        s = self.status()
                        session = s['localization_session_id']
                        if session != args.get('session_id') or not camera_restart_allowed(s):
                            return {'requested': False}
                        if session == self.camera_reset_session:
                            return {'requested': False, 'already_requested': True}
                        self.camera_reset_session = session
                        future = client.call_async(Empty.Request())
                    wait(future, 8)
                    return {'requested': True}
                finally:
                    self.destroy_client(client)
            if op in ('recover_externalnav', 'acknowledge_tracking_stop'):
                with self.vehicle_lock:
                    self.check_preparation(args.get('request_id'))
                    s = self.status()
                    if (not s.get('fcu') or not s['fcu']['connected'] or s['fcu']['armed']
                            or s['external_goal'] or s['navigation'] in ('accepting', 'executing', 'canceling')):
                        raise RuntimeError('오류 복구는 Goal 종료·시동 해제 후 가능합니다.')
                    if not s['stationary'] or not s['pose'] or not s['map_match']:
                        return {'success': False, 'message': '차량 정지·현재 위치·지도 일치를 기다립니다.'}
                    service = ('/external_navigation/reinitialize' if op == 'recover_externalnav'
                               else '/navigation/acknowledge_tracking_stop')
                    response = self.vehicle_service(Trigger, service, Trigger.Request())
                    return {'success': response.success, 'message': response.message}
            if op == 'status':
                return self.status()
            if op == 'invalidate_position':
                # An operator's position correction is evidence against the old
                # display. A later accepted observation can establish it again.
                self.position_disputed_ns = self.get_clock().now().nanoseconds
                self.position_disputed_session = self.localization_state.get('session_id')
                self.path, self.path_goal_id, self.path_at = [], None, 0.
                return {'accepted': True}
            if op == 'resume_snapshot':
                s = self.status()
                if not s.get('fcu') or not s['fcu']['connected'] or s['fcu']['armed']:
                    raise RuntimeError('복귀 위치는 시동 해제 후에만 저장합니다.')
                return {**s, 'scan': self.resume_scan if time.monotonic()-self.resume_scan_at <= .5 else None,
                        'localization': self.localization_state if time.monotonic()-self.localization_state_at <= 1.5 else {}}
            if op == 'pose':
                s = self.status()
                if not s['pose']:
                    raise RuntimeError('차량의 현재 위치를 확인 중입니다. 위치 확인 후 다시 시도하세요.')
                return s['pose']
            if op == 'planning_costmap':
                self.check_start()
                if not self.global_costmap.wait_for_service(timeout_sec=3.):
                    raise RuntimeError('실시간 경로 계산기의 비용 지도를 읽을 수 없습니다.')
                grid = wait(self.global_costmap.call_async(GetCostmap.Request()), 15).map
                info = grid.metadata
                return {'frame': grid.header.frame_id, 'width': info.size_x, 'height': info.size_y,
                        'resolution': info.resolution, 'origin': pose_dict(info.origin),
                        'data': grid.data.tobytes()}
            if op == 'plan':
                self.check_start()
                if not self.planner.wait_for_server(timeout_sec=3.):
                    raise RuntimeError('Nav2 경로 서버가 없습니다.')
                g = ComputePathToPose.Goal()
                g.goal, g.planner_id, g.use_start = self.stamped(args['pose']), 'GridBased', False
                if args.get('start') is not None:
                    g.start, g.use_start = self.stamped(args['start']), True
                acceptance = self.planner.send_goal_async(g)
                try:
                    handle = wait_plan(acceptance, 10)
                except Exception:
                    # Acceptance may arrive after cancellation/timeout.
                    def cancel_late(future):
                        try:
                            accepted = future.result()
                            if accepted and accepted.accepted:
                                accepted.cancel_goal_async()
                        except Exception:
                            pass
                    acceptance.add_done_callback(cancel_late)
                    raise
                if not handle.accepted:
                    raise RuntimeError('경로 요청이 거절됐습니다.')
                try:
                    # GuardedHybrid can spend 10 s on a long first search and
                    # retries failures within 15 s. Leave transport headroom.
                    result = wait_plan(handle.get_result_async(), max(0.1, min(17.0, float(args.get('planning_timeout', 17.0)))))
                except _PlanWaitTimeout:
                    handle.cancel_goal_async()
                    if args.get('preflight'):
                        return []
                    raise
                except Exception:
                    handle.cancel_goal_async()
                    raise
                if args.get('preflight') and result.status in (4, 6) and not result.result.path.poses:
                    return []
                if result.status != 4 or not result.result.path.poses:
                    raise RuntimeError('해당 도착 자세로 갈 수 있는 경로를 찾지 못했습니다.')
                return [pose_dict(p.pose) for p in result.result.path.poses]
            if op in ('stop_motion', 'resume_motion'):
                with self.nav_lock:
                    target = args.get('goal_id')
                    if target and op == 'stop_motion':
                        self.paused_ids.add(target)
                    if target and op == 'resume_motion':
                        self.paused_ids.discard(target)
                    if not self.motion_pause.wait_for_service(timeout_sec=1.):
                        raise RuntimeError('주행 정지 서비스를 확인할 수 없습니다.')
                    response = wait(self.motion_pause.call_async(self.motion_pause_type.Request(data=op=='stop_motion')), 3)
                    if not response.success:
                        raise RuntimeError('주행 출력 정지가 거절됐습니다.')
                    return {'accepted': True}
            if op == 'navigate':
                with self.nav_lock:
                    if args['goal_id'] in self.canceled_ids:
                        raise RuntimeError('취소된 임무는 시작하지 않습니다.')
                    s = self.status()
                    if s['map_match'] and (not s['ready'] or not s['pose']) and not s['external_goal']:
                        # Nothing was submitted: the manager may wait and retry
                        # this same goal without ambiguous duplicate actions.
                        return {'accepted': False, 'retryable': True, 'reason': s['reason']}
                    self.check_start(s)
                    if config.get('service_controls'):
                        f = s.get('fcu') or {}
                        if not f.get('connected') or not f.get('armed') or f.get('mode') != 'GUIDED':
                            raise RuntimeError('GUIDED·시동 상태가 해제됐습니다. 다시 주행 준비를 진행하세요.')
                    if self.nav_state in ('accepting', 'executing', 'canceling'):
                        raise RuntimeError('이미 실행 중인 이동 임무가 있습니다.')
                    nav_client=self.nav_through if args.get('poses') else self.nav
                    if not nav_client.wait_for_server(timeout_sec=3.):
                        raise RuntimeError('Nav2 주행 서버가 없습니다.')
                    if not self.motion_pause.wait_for_service(timeout_sec=1.):
                        raise RuntimeError('주행 정지 서비스가 없습니다. 갱신된 navigation을 실행하세요.')
                    response = wait(self.motion_pause.call_async(self.motion_pause_type.Request(data=args['goal_id'] in self.paused_ids)), 3)
                    if not response.success:
                        raise RuntimeError('주행 정지 해제를 확인하지 못했습니다.')
                    if args['observation'] or args.get('poses'):
                        poses = args.get('poses') or []
                        guides = args.get('approach_guides', 0)
                        if not 0 <= guides < max(1, len(poses)):
                            raise ValueError('접근 경유점 개수가 올바르지 않습니다.')
                        tree = self.observation_tree(through=bool(poses),
                            transit_suffix=len(poses)-guides if guides else None,
                            precise_transit=bool(args.get('precise_transit')))
                    else:
                        tree = ''
                    self.cancel_requested = False
                    self.nav_state, self.goal_id = 'accepting', args['goal_id']
                    self.path, self.path_goal_id, self.path_at = [], None, 0.
                    self.tracking_sample = None
                    self.tracking_pending = None
                    self.tracking_at = 0.
                    self.goal_started_ns = self.get_clock().now().nanoseconds
                    self.goal_targets = list(args.get('poses') or [args['pose']])
                    self.nav_feedback = {}
                    submitted_id = self.goal_id
                g = NavigateThroughPoses.Goal(poses=[self.stamped(p) for p in args['poses']],behavior_tree=tree) if args.get('poses') else NavigateToPose.Goal(pose=self.stamped(args['pose']), behavior_tree=tree)
                def feedback(msg):
                    if self.goal_id != submitted_id:
                        return
                    self.distance = msg.feedback.distance_remaining
                    f = msg.feedback
                    self.nav_feedback = {'recoveries': f.number_of_recoveries,
                        'navigation_time_s': f.navigation_time.sec + f.navigation_time.nanosec/1e9,
                        'estimated_time_remaining_s': f.estimated_time_remaining.sec + f.estimated_time_remaining.nanosec/1e9}
                    if args.get('poses'):
                        self.nav_feedback['poses_remaining'] = f.number_of_poses_remaining
                future = nav_client.send_goal_async(g, feedback_callback=feedback,
                    goal_uuid=UUID(uuid=list(uuid.UUID(hex=self.goal_id).bytes)))
                # Late acceptance is handled even if the HTTP caller times out.
                def accepted(f):
                    try:
                        handle = f.result()
                        if self.goal_id != submitted_id:
                            return
                        self.goal = handle
                        if not handle.accepted:
                            self.nav_state = 'rejected'
                            return
                        self.nav_state = 'executing'
                        def finished(done):
                            if self.goal_id != submitted_id:
                                return
                            try:
                                self.nav_state = {4:'succeeded', 5:'canceled', 6:'failed'}.get(done.result().status, 'failed')
                            except Exception:
                                self.nav_state = 'failed'
                            self.path, self.path_goal_id, self.path_at = [], None, 0.
                            self.tracking_sample = None
                            self.tracking_pending = None
                        handle.get_result_async().add_done_callback(finished)
                        if self.cancel_requested:
                            self.nav_state = 'canceling'
                            handle.cancel_goal_async()
                    except Exception:
                        self.nav_state = 'failed'
                future.add_done_callback(accepted)
                return {'goal_id': self.goal_id}
            if op == 'cancel':
                target = args.get('goal_id', self.goal_id)
                with self.nav_lock:
                    if target:
                        self.canceled_ids.add(target)
                    if target != self.goal_id:
                        return {'accepted': True}
                    self.cancel_requested = True
                if self.goal and self.goal.accepted and self.nav_state in ('executing', 'canceling'):
                    self.nav_state = 'canceling'
                    result = wait(self.goal.cancel_goal_async(), 8)
                    return {'accepted': bool(result.goals_canceling)}
                return {'accepted': self.nav_state == 'accepting'}
            if op in ('preview', 'capture', 'capture_moving'):
                now = time.monotonic()
                msg, image_at = self.image_frame
                if msg is None or now-image_at > (1. if op=='capture_moving' else 3.):
                    raise RuntimeError('새 카메라 영상이 없습니다.')
                stamp = msg.header.stamp.sec + msg.header.stamp.nanosec/1e9
                if abs(self.get_clock().now().nanoseconds/1e9-stamp) > 3.:
                    raise RuntimeError('카메라 영상 timestamp가 오래되었습니다.')
                if op in ('capture','capture_moving'):
                    if image_at <= args['after']:
                        raise RuntimeError('도착 이후의 새 영상을 기다리는 중입니다.')
                    if op=='capture' and not self.standstill.ready(now):
                        raise RuntimeError('촬영 전 차량 정지를 기다리는 중입니다.')
                elif self.preview_cache and now-self.preview_at < .5:
                    return self.preview_cache
                image_pose=None
                if op in ('capture','capture_moving'):
                    if not self.status()['pose']:raise RuntimeError('촬영 위치를 확인하지 못했어요.')
                    if op=='capture_moving' and (args.get('goal_id')!=self.goal_id or self.nav_state!='executing'):
                        raise RuntimeError('진행 중인 촬영 주행이 아니에요.')
                    image_pose=self.current_pose(msg.header.stamp)
                enc = {'rgb8':('RGB','RGB'), 'bgr8':('RGB','BGR'),
                       'rgba8':('RGBA','RGBA'), 'bgra8':('RGBA','BGRA'), 'mono8':('L','L')}
                if isinstance(msg, CompressedImage):
                    im = Image.open(io.BytesIO(bytes(msg.data))).convert('RGB')
                else:
                    if msg.encoding not in enc:
                        raise RuntimeError('지원하지 않는 카메라 encoding: '+msg.encoding)
                    mode, raw = enc[msg.encoding]
                    im = Image.frombytes(mode, (msg.width, msg.height), bytes(msg.data), 'raw', raw, msg.step).convert('RGB')
                im.thumbnail((640, 480) if op == 'preview' else (1600, 1200))
                out = io.BytesIO()
                im.save(out, format='JPEG', quality=75 if op == 'preview' else 92)
                result = {'jpeg': base64.b64encode(out.getvalue()).decode(), 'stamp': stamp,
                          'received_at': image_at, 'pose': image_pose, 'moving_capture':op=='capture_moving'}
                if op == 'preview':
                    self.preview_cache, self.preview_at = result, now
                return result
            if op == 'shutdown':
                self.execute('cancel', {})
                running.clear()
                return True
            raise ValueError('Unknown ROS operation')

    rclpy.init()
    node = Worker()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    pool = concurrent.futures.ThreadPoolExecutor(max_workers=3)
    planner_pool = concurrent.futures.ThreadPoolExecutor(max_workers=1)
    planning_cancellations = {}
    planning_lock = threading.Lock()

    def request(msg, cancellation=None):
        try:
            if cancellation is not None:
                planning_request.current = cancellation
                if cancellation.cancelled:
                    raise RuntimeError('경로 계산이 취소되었습니다.')
            result = node.execute(msg['op'], msg['args'])
            send({'id': msg['id'], 'result': result, 'state': node.status()})
        except Exception as exc:
            send({'id': msg['id'], 'error': str(exc)[:600]})
        finally:
            if cancellation is not None:
                with planning_lock:
                    planning_cancellations.pop(msg['id'], None)

    try:
        while running.is_set():
            if pipe.poll(.2):
                msg = pipe.recv()
                if msg['op'] == 'cancel_rpc':
                    with planning_lock:
                        cancellation = planning_cancellations.get(msg['target'])
                        if cancellation:
                            cancellation.cancel()
                elif msg['op'] == 'plan':
                    cancellation = _PlanRequest()
                    with planning_lock:
                        planning_cancellations[msg['id']] = cancellation
                    planner_pool.submit(request, msg, cancellation)
                else:
                    pool.submit(request, msg)
    except (EOFError, OSError):
        pass
    finally:
        try:
            node.execute('cancel', {})
        except Exception:
            pass
        pool.shutdown(wait=False, cancel_futures=True)
        with planning_lock:
            for cancellation in planning_cancellations.values():
                cancellation.cancel()
        planner_pool.shutdown(wait=False, cancel_futures=True)
        executor.shutdown(timeout_sec=3)
        node.destroy_node()
        rclpy.shutdown()
