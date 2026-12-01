"""Registration timing and AI handoff distance, independent of motion readiness.

Map matches are intermittent. Their acquisition stamps describe old observations;
continuous odometry keeps moving while a match is computed. None of these
diagnostics impose a registration deadline on driving.
"""
from collections import deque
import math


class RegistrationProgress:
    def __init__(self, history_s=10.0, handoff_distance_m=30.0):
        self.history_s = history_s
        self.handoff_distance_m = handoff_distance_m
        self.history = deque()
        self.distance = 0.0
        self.last_registration = None
        self.registration_received = None
        self.registration_distance = None
        self.last_processed = None
        self.processed_received = None

    def record_odometry(self, stamp, x, y, yaw=0.):
        if not all(math.isfinite(v) for v in (stamp, x, y, yaw)):
            return
        if self.history:
            previous = self.history[-1]
            if stamp <= previous[0]:
                return
            if stamp-previous[0] > .2:
                # Missing motion cannot justify a fresh AI resume allowance.
                # This does not revoke live navigation readiness.
                self.registration_distance = None
                self.history.clear()
            else:
                self.distance += math.hypot(x-previous[1], y-previous[2])
        self.history.append((stamp, x, y, self.distance, yaw))
        while len(self.history) > 2 and self.history[1][0] < stamp-self.history_s:
            self.history.popleft()
        if self.last_registration is not None and self.registration_distance is None:
            self.registration_distance = self.distance_at(self.last_registration)

    def distance_at(self, stamp):
        if not self.history or not self.history[0][0] <= stamp <= self.history[-1][0]:
            return None
        previous = self.history[0]
        if stamp == previous[0]:
            return previous[3]
        for current in list(self.history)[1:]:
            if stamp <= current[0]:
                fraction = (stamp-previous[0])/(current[0]-previous[0])
                return previous[3] + fraction*(current[3]-previous[3])
            previous = current
        return None

    def pose_at(self, stamp):
        """Planar odometry at the image stamp, never the latest receipt pose."""
        if not self.history or not self.history[0][0] <= stamp <= self.history[-1][0]:
            return None
        previous = self.history[0]
        if stamp == previous[0]:
            return [previous[1], previous[2], previous[4]]
        for current in list(self.history)[1:]:
            if stamp <= current[0]:
                fraction = (stamp-previous[0])/(current[0]-previous[0])
                angle = math.atan2(math.sin(current[4]-previous[4]),
                                   math.cos(current[4]-previous[4]))
                return [previous[1]+fraction*(current[1]-previous[1]),
                        previous[2]+fraction*(current[2]-previous[2]),
                        math.atan2(math.sin(previous[4]+fraction*angle),
                                   math.cos(previous[4]+fraction*angle))]
            previous = current
        return None

    def observe(self, stamp, received, accepted):
        if (not all(math.isfinite(v) for v in (stamp, received)) or stamp <= 0.
                or stamp > received+.2):
            return
        if self.last_processed is None or stamp > self.last_processed:
            self.last_processed, self.processed_received = stamp, received
        if accepted and (self.last_registration is None or stamp > self.last_registration):
            self.last_registration, self.registration_received = stamp, received
            # Count travel during computation, starting at image acquisition.
            self.registration_distance = self.distance_at(stamp)

    def snapshot(self, now):
        traveled = (max(0., self.distance-self.registration_distance)
                    if self.registration_distance is not None else None)
        return {
            'last_registration_stamp_ns': (round(self.last_registration*1e9)
                                           if self.last_registration is not None else None),
            'last_registration_age_s': (max(0., now-self.last_registration)
                                        if self.last_registration is not None else None),
            'last_registration_processing_delay_s': (
                max(0., self.registration_received-self.last_registration)
                if self.last_registration is not None else None),
            'latest_processing_delay_s': (max(0., self.processed_received-self.last_processed)
                                           if self.last_processed is not None else None),
            'latest_processed_age_s': (max(0., now-self.last_processed)
                                        if self.last_processed is not None else None),
            'distance_since_registration_m': traveled,
            # This budget is used ONLY when suspending navigation for local AI.
            'remaining_distance_m': (max(0., self.handoff_distance_m-traveled)
                                      if traveled is not None else 0.),
            'registration_state': ('odometry_tracking' if self.last_registration is not None
                                    else 'awaiting_registration'),
            'latest_processed_registered': (self.last_registration == self.last_processed
                                            if self.last_processed is not None else None),
        }
