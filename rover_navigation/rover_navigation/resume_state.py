"""
Single-use stationary AI handoff, separate from ordinary startup hints.

Scan agreement checks that the local scene stayed put; it is not global place
recognition. Ambiguous/open scenes fail closed to normal RTAB localization.
"""
import math
import time
from pathlib import Path

import yaml
import numpy as np

from rover_navigation.startup_pose import load_startup_pose


def boot_id():
    return Path('/proc/sys/kernel/random/boot_id').read_text().strip()


def scan_signature(msg):
    n = len(msg.ranges)
    if (n < 96 or not all(math.isfinite(v) for v in
                          (msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max))
            or msg.angle_increment <= 0 or msg.range_max <= msg.range_min):
        return None
    # RPLidar may report a different ray count on successive revolutions.
    # Use a fixed angular lattice rather than treating that as rover motion.
    angles = [-math.pi + i*2*math.pi/96 for i in range(96)]
    values = []
    for angle in angles:
        candidates = [round((angle+turn*2*math.pi-msg.angle_min)/msg.angle_increment)
                      for turn in (-1, 0, 1)]
        index = next((i for i in candidates if 0 <= i < n), None)
        values.append(float(msg.ranges[index]) if index is not None else float('nan'))
    return {
        'frame': msg.header.frame_id,
        'angles': angles,
        'ranges': [
            (
                v
                if math.isfinite(v) and max(0.2, msg.range_min) <= v < min(8.0, msg.range_max)
                else None
            )
            for v in values
        ],
    }


def observable_scan(signature):
    """Reject flat walls/corridors/circles with an unobservable planar motion."""
    angles, ranges = signature['angles'], signature['ranges']
    rows = []
    for i in range(96):
        indices = ((i-1) % 96, i, (i+1) % 96)
        if any(ranges[j] is None or not .2 <= ranges[j] < 8. for j in indices):
            continue
        points = [(ranges[j]*math.cos(angles[j]), ranges[j]*math.sin(angles[j]))
                  for j in indices]
        (ax, ay), (x, y), (bx, by) = points
        length = math.hypot(bx-ax, by-ay)
        if not .02 < length < .8:
            continue
        nx, ny = -(by-ay)/length, (bx-ax)/length
        rows.append((nx, ny, (-nx*y+ny*x)/4.))
    if len(rows) < 20:
        return False
    matrix = np.asarray(rows)
    values = np.linalg.eigvalsh(matrix.T @ matrix / len(rows))
    return bool(values[0] > .005 and values[0]/values[-1] > .01)


def scans_agree(reference, current):
    try:
        if not reference or not current or reference['frame'] != current['frame']:
            return False
        arrays = [d[k] for d in (reference, current) for k in ('angles', 'ranges')]
        if any(len(a) != 96 for a in arrays):
            return False
        if any(not math.isfinite(a) or not math.isfinite(b) or abs(a-b) > 1e-4
               for a, b in zip(reference['angles'], current['angles'])):
            return False
        pairs = [(i, a, b) for i, (a, b) in enumerate(zip(reference['ranges'], current['ranges']))
                 if a is not None and b is not None and math.isfinite(a) and math.isfinite(b)
                 and .2 <= a < 8. and .2 <= b < 8.]
        # Require distributed returns, not just a few unchanged obstacle rays.
        if len(pairs) < max(40, .8*sum(v is not None for v in reference['ranges'])):
            return False
        angles = sorted(reference['angles'][i] % (2*math.pi) for i, _, _ in pairs)
        gaps = [b-a for a, b in zip(angles, angles[1:])] + [angles[0]+2*math.pi-angles[-1]]
        if 2*math.pi-max(gaps) < 1.5:
            return False
        ranges = sorted(a for _, a, _ in pairs)
        if ranges[-5] - ranges[4] < .5:
            return False
        return (sum(abs(a-b) <= .12 for _, a, b in pairs) / len(pairs) >= .9
                and observable_scan(reference) and observable_scan(current))
    except (KeyError, TypeError, ValueError, IndexError):
        return False


def claim_resume(filename, database, occupancy):
    """Consume before launching: crashes/recovery cannot reuse an old handoff."""
    path = Path(filename)
    try:
        data = yaml.safe_load(path.read_text())
        if not isinstance(data, dict) or data.get('resume_version') != 1:
            return {}
        claimed = path.with_suffix('.consumed.yaml')
        path.replace(claimed)
        data = yaml.safe_load(claimed.read_text())
        if not isinstance(data, dict):
            return {}
        pose, _ = load_startup_pose(claimed, database, occupancy)
        if not pose or data.get('boot_id') != boot_id():
            return {}
        age = time.monotonic() - float(data['captured_monotonic'])
        if not 0 <= age <= 1800 or not scans_agree(data.get('scan'), data.get('scan')):
            return {}
        if data.get('stationary_verified') is not True:
            return {}
        if not 0 < float(data.get('distance_budget_m', 0)) <= 30.:
            return {}
        return data
    except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError):
        return {}


def yaw_of(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


def pose_near(actual, expected, distance=.2, angle=.15):
    return (math.hypot(actual[0]-expected[0], actual[1]-expected[1]) <= distance
            and abs(math.atan2(math.sin(actual[2]-expected[2]),
                               math.cos(actual[2]-expected[2]))) <= angle)
