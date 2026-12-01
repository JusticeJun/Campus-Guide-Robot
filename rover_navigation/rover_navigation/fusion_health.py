"""Measurement validity for local EKF fusion; predictions are not observations."""

import math


def rotate_planar_covariance(values, cosine, sine):
    """Rotate a full 6x6 pose covariance about Z, retaining cross terms."""
    result = list(values)
    # R C: only the X/Y rows differ from the identity rotation.
    for j in range(6):
        result[j] = cosine * values[j] - sine * values[6 + j]
        result[6 + j] = sine * values[j] + cosine * values[6 + j]
    # (R C) R^T: only the X/Y columns differ.
    for i in range(0, 36, 6):
        x, y = result[i], result[i + 1]
        result[i] = cosine * x - sine * y
        result[i + 1] = sine * x + cosine * y
    return result


def motion_covariance(values, source, visual_healthy=False, age=0.0, interval=0.0):
    """Keep reported uncertainty; reduce noisy ICP influence beside healthy VO.

    The Nov 15 departure had ~10x larger lidar velocity noise than camera
    noise, at twice the message rate. The old 3x sigma floor was insufficient.
    These floors are tuning bounds, not a claim of measured global accuracy.
    """
    result = list(values)
    # Losing the camera does not make ICP more accurate. In the field the old
    # .5 -> .15 switch promoted an unstable tracker by 11x at precisely that
    # point. Retain the same uncertainty through a source handover.
    linear_sigma = .5 if source == 'lidar' else .05
    angular_sigma = .15 if source == 'lidar' else .05
    for index, sigma in ((0, linear_sigma), (7, linear_sigma), (35, angular_sigma)):
        result[index] = max(result[index], sigma ** 2)
    # robot_localization corrects its current state with late twist data when
    # history replay is disabled. Account for changes since the observation,
    # including that native odometry reports interval-average velocity. Keep
    # acquisition timestamps intact; this never extends measurement health.
    lag = max(0., age) + max(0., interval) / 2
    # Use the configured gentle forward acceleration as the linear uncertainty
    # scale. This is a tuning scale, not a bound on braking or sensor error;
    # reported larger covariance and the independent motion checks still apply.
    for index in (0, 7):
        result[index] += (.15 * lag) ** 2
    result[35] += (.3 * lag) ** 2
    return result


def lidar_velocity_valid(twist, visual_twist=None, time_difference=0.0):
    """
    Reject ICP motion inconsistent with a rear-axle Ackermann base frame.

    These are measurement checks, not command limits. A missing camera still
    permits forward/reverse lidar tracking; gyro alone never sustains tracking.
    """
    # 0.5 m/s cruise plus measurement margin; reject observed ICP aliases
    # up to 1.8 m/s rather than letting them move the local frame.
    if math.hypot(twist.linear.x, twist.linear.y) > 0.75 or abs(twist.linear.y) > 0.20:
        return False
    if visual_twist is not None:
        if not math.isfinite(time_difference):
            return False
        # Compare acquisition times, not receipt times. During braking/gear
        # changes a delayed VO frame can correctly report the previous speed.
        # 0.8 m/s² is the configured smoother deceleration magnitude; the
        # extra allowance is bounded to the existing 0.8 s comparison window.
        limit = 0.25 + 0.8 * min(abs(time_difference), 0.6)
        if math.hypot(twist.linear.x-visual_twist.linear.x,
                      twist.linear.y-visual_twist.linear.y) > limit:
            return False
    return True


def gyro_covariance(values, frd=False):
    """Keep reported uncertainty/correlation; zero means unknown, not exact."""
    if len(values) != 9 or not all(math.isfinite(v) for v in values):
        return None
    if any(values[i] < 0 for i in (0, 4, 8)):
        return None
    axes = (1, -1, -1) if frd else (1, 1, 1)
    result = [v * axes[i // 3] * axes[i % 3] for i, v in enumerate(values)]
    for i in (0, 4, 8):
        result[i] = max(result[i], 0.03 ** 2)
    return result


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def valid_motion(msg, now, max_age=1.5):
    if not - 0.1 <= now - seconds(msg.header.stamp) <= max_age:
        return False
    if msg.child_frame_id != 'base_link':
        return False
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    if not all(math.isfinite(v) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w)):
        return False
    if abs(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w - 1.0) > 0.01:
        return False
    twist = msg.twist.twist
    values = (twist.linear.x, twist.linear.y, twist.angular.z)
    if not all(math.isfinite(v) for v in values):
        return False
    # Gross invalid estimates, not a command-speed limiter.
    if math.hypot(*values[:2]) > 3.0 or abs(values[2]) > 3.0:
        return False
    for matrix in (msg.pose.covariance, msg.twist.covariance):
        if not all(math.isfinite(v) for v in matrix):
            return False
        if any(matrix[i] < 0 or matrix[i] >= 9999 for i in (0, 7, 35)):
            return False
    return True


class MeasurementHealth:
    """Either independent odometry can sustain fusion, never gyro alone."""

    def __init__(self, timeout=1.5):
        self.timeout = timeout
        self.samples = {}

    def update(self, source, stamp, valid):
        previous = self.samples.get(source)
        if previous and stamp <= previous[0]:
            return False
        self.samples[source] = (stamp, valid)
        return True

    def invalidate_at_receipt(self, source, now):
        """Require a new observation after a packet with an unusable timestamp."""
        previous = self.samples.get(source)
        cutoff = max(now, previous[0]) if previous else now
        self.samples[source] = (cutoff, False)

    def active(self, now):
        return [name for name, (stamp, valid) in self.samples.items()
                if valid and - 0.1 <= now - stamp <= self.timeout]


def same_trajectory(previous, previous_distance, current, current_distance):
    """A lost frame is not a reset: native RTAB retains pose until reset countdown.

    Distance travelled is reset by RTAB on reinitialization. The pose envelope
    also detects a reset for producers/tests without that counter.
    """
    dt = seconds(current.header.stamp) - seconds(previous.header.stamp)
    if dt <= 0 or current.header.frame_id != previous.header.frame_id:
        return False
    if current_distance + .01 < previous_distance:
        return False
    a, b = previous.pose.pose.position, current.pose.pose.position
    if math.hypot(b.x-a.x, b.y-a.y) > .15 + dt:
        return False
    def yaw(q):
        return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
    angle = yaw(current.pose.pose.orientation)-yaw(previous.pose.pose.orientation)
    return abs(math.atan2(math.sin(angle), math.cos(angle))) <= .15 + dt
