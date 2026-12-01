"""Compare forward travel over time spans observed by both camera and lidar."""

from collections import deque
import math
from typing import NamedTuple


_WINDOW_NS = 2_000_000_000
_MIN_COVERAGE_NS = 1_600_000_000
_MAX_GAP_NS = 500_000_000
_ROUNDING_M = 1e-9


class _Travel(NamedTuple):
    visual: float
    lidar: float
    first_ns: int
    last_ns: int


class _ObservedSpeed:
    def __init__(self):
        # Live streams run at 10–15 Hz. Bound time and count independently.
        self.intervals = deque(maxlen=256)
        self.cutoff_ns = None

    def clear(self):
        self.intervals.clear()
        self.cutoff_ns = None

    def omit(self, stamp_ns):
        # A discarded sample provides no speed for its preceding interval.
        # A later average must not retrospectively fill this hole.
        if self.cutoff_ns is None or stamp_ns > self.cutoff_ns:
            self.cutoff_ns = stamp_ns

    def record(self, stamp_ns, speed, duration):
        if not math.isfinite(speed) or not math.isfinite(duration) or not 0. < duration <= .5:
            self.omit(stamp_ns)
            return False
        if self.intervals and stamp_ns <= self.intervals[-1][1]:
            self.clear()
            return False
        start = stamp_ns - round(duration * 1e9)
        if self.cutoff_ns is not None:
            start = max(start, self.cutoff_ns)
        if self.intervals:
            previous = self.intervals[-1][1]
            if start - previous > _MAX_GAP_NS:
                self.intervals.clear()
            else:
                start = max(start, previous)
        if start >= stamp_ns:
            return False
        self.intervals.append((start, stamp_ns, speed))
        self.cutoff_ns = stamp_ns
        oldest = stamp_ns - 2 * _WINDOW_NS - _MAX_GAP_NS
        while self.intervals[0][1] < oldest:
            self.intervals.popleft()
        return True

    def current(self):
        if self.intervals and self.cutoff_ns == self.intervals[-1][1]:
            return self.intervals[-1]
        return None


class ForwardTravelConsistency:
    def __init__(self, enabled=True):
        self.enabled = enabled
        self.tracks = {source: _ObservedSpeed() for source in ('visual', 'lidar')}
        self.direction = 0

    def reset(self, source):
        self.tracks[source].clear()
        self.direction = 0

    def omit(self, source, stamp_ns):
        if not self.enabled:
            return
        if source == 'visual':
            self.reset(source)
        self.tracks[source].omit(stamp_ns)

    def record(self, source, stamp_ns, speed, duration):
        if not self.enabled:
            return False
        if not self.tracks[source].record(stamp_ns, speed, duration):
            self.direction = 0
            return False
        if source == 'visual' and self.direction * speed <= 0:
            self.direction = 0
        return True

    def travel(self, start, end):
        """Integrate each reported interval-average speed on common observed spans."""
        cameras = iter(self.tracks['visual'].intervals)
        scans = iter(self.tracks['lidar'].intervals)
        camera, scan = next(cameras, None), next(scans, None)
        coverage = 0
        first_ns, last_ns = end, start
        visual_distance = lidar_distance = 0.
        while camera is not None and scan is not None and max(camera[0], scan[0]) < end:
            left = max(start, camera[0], scan[0])
            right = min(end, camera[1], scan[1])
            if right > left:
                duration = right - left
                first_ns = min(first_ns, left)
                last_ns = right
                coverage += duration
                visual_distance += camera[2] * duration * 1e-9
                lidar_distance += scan[2] * duration * 1e-9
            camera_end, scan_end = camera[1], scan[1]
            if camera_end <= scan_end:
                camera = next(cameras, None)
            if scan_end <= camera_end:
                scan = next(scans, None)
        # With 80% coverage in a two-second window, even all missing intervals
        # combined cannot exceed 0.4 seconds. Unknown travel is left out on both sides.
        if coverage < _MIN_COVERAGE_NS:
            return None
        return _Travel(visual_distance, lidar_distance, first_ns, last_ns)

    def uncertain_lidar(self, visual_healthy, inliers_ratio):
        camera = self.tracks['visual'].current()
        scan = self.tracks['lidar'].current()
        if not visual_healthy or camera is None or scan is None:
            self.direction = 0
            return False
        _, visual_stamp, visual_speed = camera
        lidar_stamp = scan[1]
        if abs(lidar_stamp - visual_stamp) >= _MAX_GAP_NS:
            self.direction = 0
            return False
        end = min(lidar_stamp, visual_stamp)
        middle = end - _WINDOW_NS
        recent = self.travel(middle, end)
        if (recent is None or abs(recent.visual) - abs(recent.lidar) <= .10 + _ROUNDING_M
                or visual_speed * recent.visual <= 0):
            self.direction = 0
            return False
        direction = 1 if recent.visual > 0 else -1
        if direction != self.direction:
            self.direction = 0
            earlier = self.travel(middle - _WINDOW_NS, middle)
            if (earlier is not None and recent.first_ns - earlier.last_ns <= _MAX_GAP_NS
                    and direction * earlier.visual > .40 + _ROUNDING_M
                    and abs(recent.visual) > .40 + _ROUNDING_M
                    and max(abs(recent.lidar), abs(earlier.lidar)) < .10 - _ROUNDING_M):
                self.direction = direction
        return self.direction != 0 and 0. < inliers_ratio < .30 and abs(visual_speed) > .15
