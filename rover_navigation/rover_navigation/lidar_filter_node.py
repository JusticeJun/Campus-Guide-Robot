"""Crop the front scan without inventing clear rays behind the rover."""

from copy import copy, deepcopy
from functools import lru_cache
import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


# Body coordinates are in base_link; lidar.launch.py uses the same X offset.
BASE_TO_LASER_X_M = 0.35
FRONT_MASK_RADIUS_M = 0.35
# Mask limits in base_link, including clearance around the front and sides.
_BODY_X_MIN, _BODY_X_MAX = -0.09, 0.53
_BODY_HALF_WIDTH = 0.255
# A corner's Manhattan distance bounds the length of every self-return ray.
_BODY_RANGE_BOUND = max(abs(_BODY_X_MIN - BASE_TO_LASER_X_M),
                        abs(_BODY_X_MAX - BASE_TO_LASER_X_M)) + _BODY_HALF_WIDTH


@lru_cache(maxsize=1)
def _crop_bounds(angle_min, increment, count, sensor_yaw, limit):
    first = last = None
    for index in range(count):
        angle = angle_min + index * increment + sensor_yaw
        if abs(math.atan2(math.sin(angle), math.cos(angle))) <= limit:
            if first is None:
                first = index
            last = index
    if first is None:
        raise ValueError('scan does not cover the configured front sector')
    return first, last


@lru_cache(maxsize=1)
def _cropped_directions(angle_min, increment, count, sensor_yaw, limit):
    # Use the cropped message's actual first angle for both the sector and
    # the body mask. A wrapped front sector can contain rear rays in the middle.
    directions = []
    for index in range(count):
        angle = angle_min + index * increment + sensor_yaw
        sine, cosine = math.sin(angle), math.cos(angle)
        directions.append(None if abs(math.atan2(sine, cosine)) > limit else (cosine, sine))
    return tuple(directions)


def crop_scan(msg, half_angle_deg=100.0, sensor_yaw=0.0):
    if msg.angle_increment <= 0 or not math.isfinite(msg.angle_increment):
        raise ValueError('expected ascending scan angles')
    if not 0 < half_angle_deg <= 180:
        raise ValueError('front half-angle must be in (0,180]')
    limit = math.radians(half_angle_deg) + 1e-6
    if not math.isfinite(sensor_yaw):
        raise ValueError('sensor yaw must be finite')
    # Keep ray order/time even if the vehicle-front sector wraps in laser frame.
    first, last = _crop_bounds(msg.angle_min, msg.angle_increment, len(msg.ranges),
                               sensor_yaw, limit)
    # Give the outgoing scan its own header and independent cropped arrays.
    out = copy(msg)
    out.header = deepcopy(msg.header)
    out.ranges = list(msg.ranges[first:last + 1])
    out.intensities = list(msg.intensities[first:last + 1])
    out.angle_min = msg.angle_min + first * msg.angle_increment
    out.angle_max = msg.angle_min + last * msg.angle_increment
    directions = _cropped_directions(out.angle_min, out.angle_increment, len(out.ranges),
                                     sensor_yaw, limit)
    minimum, maximum = max(msg.range_min, 0.15), msg.range_max
    ranges = out.ranges
    # REP-117: NaN marks rejected/self returns, not free-space evidence.
    for i, (distance, direction) in enumerate(zip(ranges, directions)):
        if direction is None or distance == -math.inf:
            ranges[i] = math.nan
        elif math.isfinite(distance):
            if distance < minimum or distance > maximum:
                ranges[i] = math.nan
            elif distance <= _BODY_RANGE_BOUND:
                cosine, sine = direction
                x, y = BASE_TO_LASER_X_M + distance * cosine, distance * sine
                if _BODY_X_MIN <= x <= _BODY_X_MAX and abs(y) <= _BODY_HALF_WIDTH:
                    ranges[i] = math.nan
    # LaserScan stamp denotes its FIRST ray, which changes after cropping.
    ns = msg.header.stamp.sec * 1000000000 + msg.header.stamp.nanosec
    ns += round(first * msg.time_increment * 1e9)
    out.header.stamp.sec, out.header.stamp.nanosec = divmod(ns, 1000000000)
    return out


def mask_near_returns(scan):
    """Mask radial returns in the navigation scan without reporting free space."""
    out = copy(scan)
    out.ranges = scan.ranges[:]
    distances = np.frombuffer(out.ranges, dtype=np.float32)
    distances[distances <= FRONT_MASK_RADIUS_M] = np.nan
    out.range_min = max(scan.range_min, FRONT_MASK_RADIUS_M)
    return out


class FrontScan(Node):
    def __init__(self):
        super().__init__('front_scan')
        self.half_angle = self.declare_parameter('half_angle_deg', 100.0).value
        self.sensor_yaw = self.declare_parameter('sensor_yaw', 0.0).value
        self.pub = self.create_publisher(LaserScan, '/scan_front', qos_profile_sensor_data)
        self.safety_pub = self.create_publisher(
            LaserScan, '/scan_front_safety', qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan_raw', self.callback, qos_profile_sensor_data)

    def callback(self, msg):
        try:
            front = crop_scan(msg, self.half_angle, self.sensor_yaw)
            self.safety_pub.publish(front)
            self.pub.publish(mask_near_returns(front))
        except ValueError as exc:
            self.get_logger().error(str(exc), throttle_duration_sec=5.0)


def main(args=None):
    rclpy.init(args=args)
    node = FrontScan()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
