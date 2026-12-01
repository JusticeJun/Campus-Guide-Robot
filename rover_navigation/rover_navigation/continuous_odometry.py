"""Integrate filtered body motion without exposing retrospective pose corrections.

This is the continuous local frame, not global localization. Callers retain
ownership of measurement freshness and tracking health. A gap is unobserved
motion: it increases uncertainty but is never filled with invented travel.
"""

from copy import copy
import math

from nav_msgs.msg import Odometry
from rover_navigation.heading_reference import HeadingReference


class ContinuousOdometry:
    """SE(2) integration at EKF output stamps, with explicit tracking gaps."""

    def __init__(self, max_step_s=0.2, *, both_sensors_fresh=None):
        self.max_step_s = max_step_s
        self.x = self.y = self.yaw = 0.0
        self._previous = None
        self._covariance = None
        self._gap = False
        self.heading_reference = HeadingReference(both_sensors_fresh)

    def mark_gap(self):
        """The next observation starts a new motion segment, not a bridge."""
        self._gap = True
        self.heading_reference.reset_reference()

    @staticmethod
    def _stamp_ns(msg):
        return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec

    def update(self, msg):
        """Return a copy with continuous pose, or None for an old/duplicate stamp.

        Measured twist, frame IDs, timestamp and correlations are preserved.
        A bounded visual attitude correction is not physical angular velocity.
        Absolute EKF position and orientation do not set this frame.
        """
        previous = self._previous
        stamp_ns = self._stamp_ns(msg)
        dt = 0.0
        if previous is not None:
            dt = (stamp_ns - previous[0]) * 1e-9
            if dt <= 0.0:
                return None

        covariance = list(msg.pose.covariance)
        stamp = stamp_ns * 1e-9
        correction = 0.0
        increments = {0: 0.0, 7: 0.0, 35: 0.0}
        if previous is not None:
            if self._gap or dt > self.max_step_s:
                self.heading_reference.reset_reference()
                # Bounds describe uncertainty about missing motion, not a
                # claim that the vehicle actually travelled this distance.
                increments = {0: (.5 * dt) ** 2, 7: (.5 * dt) ** 2,
                              35: (.36 * dt) ** 2}
            else:
                new = msg.twist.twist
                vx = .5 * (previous[1] + new.linear.x)
                vy = .5 * (previous[2] + new.linear.y)
                angle = .5 * (previous[3] + new.angular.z) * dt
                correction = self.heading_reference.step(stamp, dt)
                angle += correction
                half_angle = angle / 2
                sinc = math.sin(half_angle) / half_angle if abs(half_angle) > 1e-8 else 1.0
                # Exponential integration of the trapezoidal body twist gives
                # exact circular motion for constant speed and turn rate.
                heading = self.yaw + half_angle
                c, s = math.cos(heading), math.sin(heading)
                scale = dt * sinc
                dx, dy = scale * (c * vx - s * vy), scale * (s * vx + c * vy)
                self.x += dx
                self.y += dy
                self.yaw = math.atan2(math.sin(self.yaw + angle), math.cos(self.yaw + angle))

                # Adjacent estimates share observations; do not assume their
                # averaging halves uncertainty as independent samples would.
                xx, yy, xy, ww = (
                    .5 * (old + msg.twist.covariance[i])
                    for old, i in zip(previous[4], (0, 7, 1, 35))
                )
                yaw_variance = self._covariance[35] + .25 * dt * dt * ww
                increments = {
                    0: scale * scale * max(0.0, c*c*xx + s*s*yy - 2*c*s*xy)
                       + dy * dy * yaw_variance,
                    7: scale * scale * max(0.0, s*s*xx + c*c*yy + 2*c*s*xy)
                       + dx * dx * yaw_variance,
                    35: dt * dt * max(0.0, ww),
                }

        for index in (0, 7, 35):
            prior = self._covariance[index] if self._covariance is not None else 0.0
            # Adding nonnegative diagonal uncertainty retains the incoming
            # covariance's correlations and positive-semidefinite property.
            # The tiny floor is numerical only, not an accuracy assertion.
            covariance[index] = max(covariance[index], prior, 1e-9) + .001 * dt + increments[index]

        # The public pose is entirely recomputed. Copy only the original header
        # and measured twist, retaining all axes and covariance correlations.
        output = Odometry()
        output.header.frame_id = msg.header.frame_id
        output.header.stamp = copy(msg.header.stamp)
        output.child_frame_id = msg.child_frame_id
        output.twist.twist.linear = copy(msg.twist.twist.linear)
        output.twist.twist.angular = copy(msg.twist.twist.angular)
        output.twist.covariance = msg.twist.covariance.copy()
        output.pose.pose.position.x = self.x
        output.pose.pose.position.y = self.y
        output.pose.pose.position.z = 0.0
        output.pose.pose.orientation.x = output.pose.pose.orientation.y = 0.0
        output.pose.pose.orientation.z = math.sin(self.yaw / 2)
        output.pose.pose.orientation.w = math.cos(self.yaw / 2)
        output.pose.covariance = covariance
        self.heading_reference.record(stamp, self.x, self.y, self.yaw)
        # Only these immutable scalars are used by the next integration step.
        # Keep the returned message independent without copying a second full
        # pose/header/covariance tree for this private motion baseline.
        twist = msg.twist.twist
        self._previous = (
            stamp_ns, twist.linear.x, twist.linear.y, twist.angular.z,
            tuple(msg.twist.covariance[i] for i in (0, 7, 1, 35)),
        )
        self._covariance = covariance
        self._gap = False
        return output
