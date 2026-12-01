"""
Bound delayed, independent visual heading corrections in a continuous frame.

This is a local odometry reference, never an FCU EKF or global map pose.
Acquisition-time comparisons avoid interpreting camera delay as vehicle motion.
"""
from bisect import bisect_left
from collections import deque
import math


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class HeadingReference:
    def __init__(self, both_sensors_fresh=None):
        self.both_sensors_fresh = both_sensors_fresh
        self.grace_deadline = None
        self.history = deque()
        self.correction = 0.0
        self.error = 0.0
        self.expires = -math.inf
        self.last_observation = -math.inf
        self.disagreement_since = None
        self.disagreement_latched = False
        self.accepted = self.rejected = 0
        self.lateral_error = self.yaw_error = None
        self.pending = None

    def reset_reference(self):
        """Discard the old correction when the tracker resets or loses continuity."""
        if (self.grace_deadline is not None
                and self.last_observation - self.disagreement_since >= 1.0):
            self.disagreement_latched = True
        self.grace_deadline = None
        self.error = 0.0
        self.expires = -math.inf
        self.disagreement_since = None
        self.history.clear()
        self.last_observation = -math.inf
        self.pending = None

    def record(self, stamp, x, y, yaw):
        self.history.append((stamp, x, y, yaw, self.correction))
        while self.history and self.history[0][0] < stamp - 3.0:
            self.history.popleft()
        if self.pending and self.pending[0] <= stamp:
            pending, self.pending = self.pending, None
            self.observe(*pending)

    def sample(self, stamp):
        rows = list(self.history)
        if len(rows) < 2 or not rows[0][0] <= stamp <= rows[-1][0]:
            return None
        i = max(1, bisect_left([r[0] for r in rows], stamp))
        a, b = rows[i-1], rows[i]
        if not 0. < b[0]-a[0] <= .2:
            return None
        fraction = (stamp-a[0])/(b[0]-a[0])
        return (a[1]+fraction*(b[1]-a[1]), a[2]+fraction*(b[2]-a[2]),
                a[3]+fraction*wrap(b[3]-a[3]), a[4]+fraction*(b[4]-a[4]))

    def _dual_tracking(self, stamp):
        return self.both_sensors_fresh is not None and self.both_sensors_fresh(stamp)

    def check_grace_deadline(self, now):
        if self.grace_deadline is None or self.disagreement_latched:
            return
        if not self._dual_tracking(self.last_observation):
            self.grace_deadline = min(self.grace_deadline, self.disagreement_since + 1.0)
        if now >= self.grace_deadline:
            self.disagreement_latched = True

    def _check_disagreement(self, stamp):
        lateral = abs(self.lateral_error)
        yaw = abs(self.yaw_error)
        both_fresh = lateral > .45 and yaw <= .20 and self._dual_tracking(stamp)
        if lateral <= (.50 if both_fresh else .45) and yaw <= .20:
            self.disagreement_since = self.grace_deadline = None
            return

        moderate = both_fresh and lateral <= .60
        if self.disagreement_since is None:
            self.disagreement_since = stamp
            if moderate:
                self.grace_deadline = stamp + 20.0
        if self.grace_deadline is not None and not moderate:
            self.grace_deadline = min(self.grace_deadline, self.disagreement_since + 1.0)
        deadline = (self.disagreement_since + 1.0 if self.grace_deadline is None
                    else self.grace_deadline)
        if stamp >= deadline:
            self.disagreement_latched = True

    def observe(self, stamp, x, y, yaw):
        if not all(math.isfinite(v) for v in (stamp, x, y, yaw)):
            return False
        if stamp <= self.last_observation or len(self.history) < 2:
            return False
        # Fresh camera callbacks can precede the next 20 Hz EKF publication.
        # Defer briefly, never extrapolate an observation from future history.
        if 0. < stamp-self.history[-1][0] <= .2:
            if self.pending is None or stamp > self.pending[0]:
                self.pending = (stamp, x, y, yaw)
            return False
        sample = self.sample(stamp)
        if sample is None or self.history[-1][0] - stamp > 1.5:
            self.rejected += 1
            return False
        self.last_observation = stamp
        px, py, heading, applied = sample
        self.yaw_error = wrap(yaw-heading)
        self.lateral_error = -math.sin(yaw)*(px-x) + math.cos(yaw)*(py-y)
        self._check_disagreement(stamp)
        error = wrap(self.yaw_error - (self.correction-applied))
        if abs(error) > .20:
            self.rejected += 1
            self.error = 0.0
            self.expires = -math.inf
            return False
        self.error, self.expires = error, stamp+1.5
        self.accepted += 1
        return True

    def step(self, stamp, dt):
        if stamp > self.expires or not 0.0 < dt <= .2:
            return 0.0
        # At 20 Hz, at most 0.0015 rad per publication. No retrospective pose
        # overwrite, and no imported position correction or timestamp rewrite.
        change = max(-.03*dt, min(.03*dt, self.error*min(1.0, dt/.5)))
        self.error -= change
        self.correction += change
        return change
