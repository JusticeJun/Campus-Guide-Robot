import math
import time

from geometry_msgs.msg import Twist
from mavros_msgs.msg import PositionTarget, State
from mavros_msgs.srv import SetMode
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rover_navigation.external_navigation import DriveState
from std_msgs.msg import UInt8, Bool
from sensor_msgs.msg import LaserScan
from rover_navigation.speed_policy import (
    AccelerationLimiter, MAXIMUM_ACCELERATION, MAXIMUM_FORWARD_SPEED, MAXIMUM_REVERSE_SPEED,
)


def bounded_motion(speed, yaw_rate, max_speed, minimum_turning_radius,
                   max_reverse_speed=0.0):
    speed = max(-min(max(0.0, max_reverse_speed), MAXIMUM_REVERSE_SPEED),
                min(float(speed), max_speed, MAXIMUM_FORWARD_SPEED))
    if speed == 0.0:
        return 0.0, 0.0
    max_yaw_rate = abs(speed) / minimum_turning_radius
    return speed, max(-max_yaw_rate, min(float(yaw_rate), max_yaw_rate))


def make_position_target(speed, yaw_rate):
    command = PositionTarget()
    command.coordinate_frame = PositionTarget.FRAME_BODY_NED
    command.type_mask = (
        PositionTarget.IGNORE_PX
        | PositionTarget.IGNORE_PY
        | PositionTarget.IGNORE_PZ
        | PositionTarget.IGNORE_VZ
        | PositionTarget.IGNORE_AFX
        | PositionTarget.IGNORE_AFY
        | PositionTarget.IGNORE_AFZ
        | PositionTarget.IGNORE_YAW
    )
    command.velocity.x = speed
    command.velocity.y = 0.0
    command.yaw_rate = yaw_rate
    return command


class PixhawkCommandAdapter(Node):
    """Keep MAVROS/Pixhawk as the low-level boundary for Nav2 commands."""

    def __init__(self):
        super().__init__('pixhawk_command_adapter')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('command_timeout_s', 0.5)
        self.declare_parameter('publish_rate_hz', 10.0)
        self.declare_parameter('maximum_speed_m_s', MAXIMUM_FORWARD_SPEED)
        self.declare_parameter('maximum_reverse_speed_m_s', 0.0)
        self.declare_parameter('minimum_turning_radius_m', 1.7)
        self.declare_parameter('maximum_acceleration_m_s2', MAXIMUM_ACCELERATION)
        self.hold_on_fault = self.declare_parameter('hold_on_fault', False).value
        self.require_externalnav = self.declare_parameter('require_externalnav', False).value
        self.require_scan = self.declare_parameter('require_scan', False).value
        self.scan_timeout = self.declare_parameter('scan_timeout_s', 2.0).value
        self.scan_stamp = None
        if self.require_scan:
            self.create_subscription(LaserScan, '/scan_front_safety', self.scan_callback,
                                     qos_profile_sensor_data)
        self.externalnav_waiting = False
        self.externalnav_ready = False
        self.externalnav_at = -float('inf')
        if self.require_externalnav:
            self.create_subscription(
                UInt8, '/external_navigation/drive_state', self.externalnav_callback, 1
            )
        self.hold_pending = self.guard_stop = False
        self.fcu_state = None
        self.fcu_state_time = -float('inf')
        self.hold_future = None
        self.hold_request_time = -float('inf')
        if self.hold_on_fault:
            self.hold_client = self.create_client(SetMode, '/mavros/set_mode')
            self.create_subscription(
                State, '/mavros/state', self.state_callback, qos_profile_sensor_data
            )
            self.create_subscription(
                Bool,
                '/navigation/stop_latched',
                self.stop_callback,
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
            )
        self.last_command = None
        self.last_command_time_ns = None
        self.publisher = self.create_publisher(PositionTarget, '/mavros/setpoint_raw/local', 10)
        self.create_subscription(
            Twist,
            self.get_parameter('cmd_vel_topic').value,
            self.command_callback,
            10,
        )
        rate = float(self.get_parameter('publish_rate_hz').value)
        if rate <= 0.0:
            raise ValueError('publish_rate_hz must be positive')
        self.acceleration_limiter = AccelerationLimiter(
            float(self.get_parameter('maximum_acceleration_m_s2').value), 1.0 / rate)
        self.create_timer(1.0 / rate, self.publish_command)

    def command_callback(self, msg):
        if not math.isfinite(msg.linear.x) or not math.isfinite(msg.angular.z):
            self.request_fault_hold('non-finite command')
            self.last_command = None
            self.last_command_time_ns = None
            self.publish_command()
            self.get_logger().error('Rejected non-finite Nav2 command')
            return
        self.last_command = bounded_motion(
            msg.linear.x,
            msg.angular.z,
            self.get_parameter('maximum_speed_m_s').value,
            self.get_parameter('minimum_turning_radius_m').value,
            self.get_parameter('maximum_reverse_speed_m_s').value,
        )
        self.last_command_time_ns = self.get_clock().now().nanoseconds
        if self.last_command[0] == 0.0:
            self.publish_command()

    def externalnav_callback(self, msg):
        """Consume readiness separately from upstream navigation readiness."""
        if getattr(self, 'externalnav_waiting', False) and msg.data == DriveState.READY:
            self.last_command = self.last_command_time_ns = None
        self.externalnav_waiting = msg.data == DriveState.WAITING_FOR_REPORT
        self.externalnav_ready = msg.data == DriveState.READY
        self.externalnav_at = time.monotonic()
        if not self.externalnav_ready:
            self.publish_command()

    def scan_callback(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        now = self.get_clock().now().nanoseconds * 1e-9
        if msg.ranges and -0.1 <= now - stamp <= self.scan_timeout:
            self.scan_stamp = stamp

    def scan_blocked(self):
        # Humble CollisionMonitor ignores stale sources instead of stopping.
        # Pause output without HOLD/latching; fresh scan resumes the same goal.
        if not getattr(self, 'require_scan', False):
            return False
        return self.scan_stamp is None or not -0.1 <= (
            self.get_clock().now().nanoseconds * 1e-9 - self.scan_stamp
        ) <= self.scan_timeout

    def externalnav_blocked(self):
        """Stop even if the bridge dies without publishing a final false value."""
        # Match the guard's heartbeat grace period; do not extend command expiry.
        return getattr(self, 'require_externalnav', False) and (
            not self.externalnav_ready or time.monotonic() - self.externalnav_at > 2.0
        )

    def state_callback(self, msg):
        self.fcu_state = msg
        self.fcu_state_time = time.monotonic()
        self.service_fault_hold()

    def stop_callback(self, msg):
        self.guard_stop = msg.data
        if msg.data:
            self.request_fault_hold('navigation stop latched')
        self.service_fault_hold()

    def request_fault_hold(self, reason):
        if not getattr(self, 'hold_on_fault', False):
            return
        if not self.hold_pending:
            self.get_logger().error('Requesting FCU HOLD: ' + reason)
        self.hold_pending = True

    def service_fault_hold(self):
        if not getattr(self, 'hold_on_fault', False) or not self.hold_pending:
            return
        state = self.fcu_state
        if state is None or not state.connected or time.monotonic() - self.fcu_state_time > 2.0:
            return
        if state.mode == 'HOLD':
            if self.hold_future is not None:
                self.hold_client.remove_pending_request(self.hold_future)
                self.hold_future = None
            # A service acknowledgement is not proof of a mode change. Require
            # FCU telemetry and a cleared guard before accepting a new command.
            if not self.guard_stop:
                self.hold_pending = False
                self.last_command = self.last_command_time_ns = None
            return
        if state.mode != 'GUIDED':
            return  # Never override an operator's MANUAL/other mode.
        now = time.monotonic()
        if self.hold_future is not None:
            if self.hold_future.done():
                try:
                    reply = self.hold_future.result()
                    if reply is None or not reply.mode_sent:
                        self.get_logger().error('FCU HOLD request rejected; will retry')
                except Exception as error:
                    self.get_logger().error(f'FCU HOLD request failed: {error}')
                self.hold_future = None
            elif now - self.hold_request_time < 2.0:
                return
            else:
                self.hold_client.remove_pending_request(self.hold_future)
                self.hold_future = None
        if now - self.hold_request_time < 1.0 or not self.hold_client.service_is_ready():
            return
        request = SetMode.Request()
        request.custom_mode = 'HOLD'
        self.hold_future = self.hold_client.call_async(request)
        self.hold_request_time = now

    def publish_command(self):
        timeout_ns = self.get_parameter('command_timeout_s').value * 1e9
        age_ns = (self.get_clock().now().nanoseconds - self.last_command_time_ns
                  if self.last_command_time_ns is not None else None)
        stale = age_ns is None or not 0 <= age_ns <= timeout_ns
        # Keep publishing zero during a controller scheduling gap. Allow
        # 1.5 seconds at zero for fresh commands before escalating to HOLD.
        if self.last_command and self.last_command[0] and (
                age_ns is None or age_ns < 0 or age_ns > timeout_ns + 1_500_000_000):
            self.request_fault_hold('command watchdog expired during motion')
        external_block = self.externalnav_blocked()
        report_pause = (getattr(self, 'externalnav_waiting', False)
                        and time.monotonic() - self.externalnav_at <= 2.0)
        if (
            external_block
            and not report_pause
            and self.last_command is not None
            and abs(self.last_command[0]) > 0.0
        ):
            self.request_fault_hold('external navigation unavailable')
        self.service_fault_hold()
        blocked = (
            stale or external_block or self.scan_blocked() or getattr(self, 'hold_pending', False)
        )
        speed, yaw_rate = (0.0, 0.0) if blocked else (self.last_command or (0.0, 0.0))
        speed, yaw_rate = self.acceleration_limiter.step(speed, yaw_rate, time.monotonic())
        command = make_position_target(speed, yaw_rate)
        command.header.stamp = self.get_clock().now().to_msg()
        self.publisher.publish(command)

    def destroy_node(self):
        for _ in range(3):
            command = make_position_target(0.0, 0.0)
            command.header.stamp = self.get_clock().now().to_msg()
            self.publisher.publish(command)
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = PixhawkCommandAdapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
