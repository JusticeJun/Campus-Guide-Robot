"""Apply the map-navigation speed policy after per-map configuration selection."""

import math

# Scale the previous 0.5 m/s policy by 0.8, preserving its speed ratios.
MAXIMUM_FORWARD_SPEED = 0.4
MAXIMUM_REVERSE_SPEED = 0.32
MINIMUM_TURN_SPEED = 0.28
MINIMUM_APPROACH_SPEED = 0.24
MAXIMUM_YAW_RATE = 0.288
MAXIMUM_YAW_ACCELERATION = 0.4
MAXIMUM_ACCELERATION = 0.12  # m/s²; 0 -> 0.4 m/s takes at least 3.3 seconds.


class ReverseTravelBudget:
    """Track a continuous reverse maneuver in odom, across stops and replans."""

    def __init__(self, limit):
        self.limit = limit
        self.anchor = None
        self.reverse = 0.0
        self.forward = 0.0

    def observe(self, x, y, yaw):
        if self.anchor is not None:
            ax, ay, heading = self.anchor
            dx, dy = x - ax, y - ay
            distance = math.hypot(dx, dy)
            if distance < .02:
                return
            along = dx * math.cos(heading) + dy * math.sin(heading)
            if along < -.01:
                self.reverse += distance
                self.forward = 0.0
            elif along > .01:
                self.forward += along
                if self.forward >= .25:
                    self.reverse = 0.0
        self.anchor = x, y, yaw

    def scale(self, speed):
        if speed >= 0.0 or self.limit <= 0.0:
            return 1.0
        # Allow for the last observed sample and vehicle response. Decelerate
        # across the final 35 cm; never raise a command reduced upstream.
        remaining = max(0.0, self.limit - .12 - self.reverse)
        return min(1.0, remaining / .35)


class AccelerationLimiter:
    """
    Ramp outgoing motion, including resumes after downstream safety stops.

    Decreases and zero bypass the ramp. Scale yaw with speed to keep the
    requested curvature. Do not accumulate acceleration credit during stalls.
    """

    def __init__(self, acceleration=MAXIMUM_ACCELERATION, period=0.1):
        if not math.isfinite(acceleration) or acceleration <= 0:
            raise ValueError('acceleration must be finite and positive')
        if not math.isfinite(period) or period <= 0:
            raise ValueError('period must be finite and positive')
        self.acceleration = min(acceleration, MAXIMUM_ACCELERATION)
        self.period = period
        self.speed = 0.0
        self.at = None

    def step(self, speed, yaw_rate, now):
        dt = 0.0 if self.at is None else max(0.0, min(now - self.at, self.period))
        self.at = now
        if speed == 0.0 or speed * self.speed < 0.0:
            # A direction reversal must pass through a published zero command.
            self.speed = 0.0
            return 0.0, 0.0
        limited = math.copysign(min(abs(speed), abs(self.speed) + self.acceleration * dt), speed)
        self.speed = limited
        return limited, yaw_rate * (limited / speed)


def apply_speed_policy(params, turn_speed=MINIMUM_TURN_SPEED):
    """Use native RPP curvature regulation; allow a bounded field comparison."""
    turn_speed = float(turn_speed)
    if (
        not math.isfinite(turn_speed)
        or not MINIMUM_TURN_SPEED <= turn_speed <= MAXIMUM_FORWARD_SPEED
    ):
        raise ValueError('turn_speed_m_s must be between 0.28 and 0.4 m/s')
    controller = params['controller_server']['ros__parameters']['FollowPath']
    if controller['plugin'] != (
        'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController'
    ):
        raise ValueError('Speed policy requires the RegulatedPurePursuitController')
    controller.update(
        {
            'desired_linear_vel': MAXIMUM_FORWARD_SPEED,
            'min_approach_linear_velocity': MINIMUM_APPROACH_SPEED,
            'use_regulated_linear_velocity_scaling': True,
            'regulated_linear_scaling_min_radius': 3.0,
            'regulated_linear_scaling_min_speed': turn_speed,
        }
    )
    smoother = params['velocity_smoother']['ros__parameters']
    smoother['max_velocity'][0] = min(float(smoother['max_velocity'][0]), MAXIMUM_FORWARD_SPEED)
    smoother['max_velocity'][2] = min(float(smoother['max_velocity'][2]), MAXIMUM_YAW_RATE)
    smoother['min_velocity'][0] = max(float(smoother['min_velocity'][0]), -MAXIMUM_REVERSE_SPEED)
    smoother['min_velocity'][2] = max(float(smoother['min_velocity'][2]), -MAXIMUM_YAW_RATE)
    # Ramp both components together so acceleration limiting preserves the
    # controller's steering curvature instead of briefly changing its arc.
    smoother['scale_velocities'] = True
    # Bound acceleration even when an older map supplies a faster ramp.
    smoother['max_accel'][0] = min(float(smoother['max_accel'][0]), MAXIMUM_ACCELERATION)
    smoother['max_accel'][2] = min(float(smoother['max_accel'][2]), MAXIMUM_YAW_ACCELERATION)
    smoother['smoothing_frequency'] = 20.0
    return turn_speed
