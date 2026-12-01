#!/usr/bin/env python3
"""Compare a recorded turn in odom axes and against the session's occupancy map.

Run with ROS Humble sourced. No ROS graph or live vehicle is used.
"""
import argparse
from contextlib import closing
from bisect import bisect_right
import json
import math
from pathlib import Path
import sqlite3

import numpy as np
from PIL import Image
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.ndimage import distance_transform_edt
from scipy.spatial.transform import Rotation
import yaml


def messages(session, topic, start=None, end=None):
    for bag in sorted((session / 'bag').glob('*.db3'), key=lambda p: int(p.stem.split('_')[-1])):
        with closing(sqlite3.connect(bag.resolve().as_uri() + '?mode=ro', uri=True)) as db:
            row = db.execute('SELECT id,type FROM topics WHERE name=?', (topic,)).fetchone()
            if row is None:
                continue
            cls = get_message(row[1])
            for timestamp, blob in db.execute(
                    'SELECT timestamp,data FROM messages WHERE topic_id=? AND timestamp BETWEEN ? AND ? ORDER BY timestamp',
                    (row[0], int(start * 1e9) if start else 0, int(end * 1e9) if end else 2**63-1)):
                yield timestamp * 1e-9, deserialize_message(blob, cls)


def stamp(header):
    return header.stamp.sec + 1e-9 * header.stamp.nanosec


def pose(position, rotation):
    yaw = math.atan2(2*(rotation.w*rotation.z + rotation.x*rotation.y),
                     1-2*(rotation.y**2 + rotation.z**2))
    return np.array([position.x, position.y, yaw])


def poses(session, topic, start, end):
    rows = [(stamp(msg.header), pose(msg.pose.pose.position, msg.pose.pose.orientation))
            for _, msg in messages(session, topic, start, end)]
    rows.sort(key=lambda row: row[0])
    return [r[0] for r in rows], [r[1] for r in rows]


def interpolate(series, t, gap):
    times, values = series
    i = bisect_right(times, t)
    if i and times[i-1] == t:
        return values[i-1]
    if i == 0 or i == len(times) or times[i]-times[i-1] > gap:
        return None
    delta = values[i] - values[i-1]
    delta[2] = math.remainder(delta[2], 2*math.pi)
    return values[i-1] + delta*((t-times[i-1])/(times[i]-times[i-1]))


def transform(points, planar):
    x, y, yaw = planar
    c, s = math.cos(yaw), math.sin(yaw)
    return points @ np.array([[c,s],[-s,c]]) + [x,y]


def compare(session, seconds, end):
    if end is None:
        statuses = messages(session, '/localization/fusion_status')
        def disagreement(msg):
            reference = json.loads(msg.data)['visual_reference']
            return reference.get('disagreement_latched', reference.get('fault', False))

        end = next((t for t, msg in statuses if disagreement(msg)), None)
    if end is None:
        raise ValueError('No recorded visual-reference fault in this session')
    start = end-seconds
    fused = poses(session, '/odom', start-2, end+1)
    visual = poses(session, '/localization/visual_measurement', start-2, end+1)
    meta = yaml.safe_load((session/'map.yaml').read_text())
    pixels = np.asarray(Image.open(session/meta['image']).convert('L'), dtype=float)/255.
    occupied_probability = pixels if meta['negate'] else 1.-pixels
    occupied = occupied_probability > meta['occupied_thresh']
    known = occupied | (occupied_probability < meta['free_thresh'])
    distance = distance_transform_edt(~occupied)*meta['resolution']
    scans = list(messages(session, '/scan_front', start-1, end+1))
    frames = {scan.header.frame_id for _, scan in scans}
    if not frames:
        raise ValueError('No scans in the selected time window')
    static = {}
    for _, msg in messages(session, '/tf_static'):
        for tr in msg.transforms:
            if tr.header.frame_id == 'base_link' and tr.child_frame_id in frames:
                static[tr.child_frame_id] = tr.transform
        if frames == static.keys():
            break
    if frames != static.keys():
        raise ValueError(f'Missing base_link sensor transforms for {frames-static.keys()}')
    map_tf = []
    for rx, msg in messages(session, '/tf', start-2, end+1):
        for tr in msg.transforms:
            if tr.header.frame_id == 'map' and tr.child_frame_id == 'odom':
                map_tf.append((stamp(tr.header), pose(tr.transform.translation, tr.transform.rotation)))
    map_tf.sort(key=lambda row: row[0])
    map_times = [r[0] for r in map_tf]
    offsets, scores = [], []
    for _, scan in scans:
        t = stamp(scan.header)
        if not start <= t <= end:
            continue
        o, v = interpolate(fused,t,.2), interpolate(visual,t,1.)
        j = bisect_right(map_times, t)-1
        if o is None or v is None or j < 0:
            continue
        offsets.append((t, o[:2]-v[:2], v[2]))
        radii = np.asarray(scan.ranges)
        mask = np.isfinite(radii) & (radii >= scan.range_min) & (radii < scan.range_max)
        a = scan.angle_min + np.flatnonzero(mask)*scan.angle_increment
        points = np.column_stack((radii[mask]*np.cos(a), radii[mask]*np.sin(a), np.zeros(len(a))))
        tr = static[scan.header.frame_id]
        q, p = tr.rotation, tr.translation
        base = Rotation.from_quat([q.x,q.y,q.z,q.w]).apply(points)[:,:2] + [p.x,p.y]
        def grid(candidate):
            world = transform(transform(base,candidate), map_tf[j][1])
            x,y,angle = meta['origin']
            local = transform(world-[x,y], (0.,0.,-angle))
            col,row = np.floor(local/meta['resolution']).astype(int).T
            return known.shape[0]-1-row, col
        cells = [grid(candidate) for candidate in (o,v)]
        use = np.ones(len(points), dtype=bool)
        for row,col in cells:
            inside = (row>=0)&(row<known.shape[0])&(col>=0)&(col<known.shape[1])
            valid = inside.copy()
            valid[inside] = known[row[inside],col[inside]]
            use &= valid
        if use.sum() >= 10:
            scores.append([float(np.median(distance[row[use],col[use]])) for row,col in cells])
    if len(offsets)<2:
        raise ValueError('Insufficient synchronized observations around the fault')
    t0,d0,h0 = offsets[0]
    t1,d1,h1 = offsets[-1]
    n0, n1 = [np.array([-math.sin(h),math.cos(h)]) for h in (h0,h1)]
    print(session.name, 'matched_scans',len(offsets),'span_s',round(t1-t0,2))
    print('signed lateral change / rotation contribution / relative translation contribution (cm)',
          np.round(100*np.array([n1@d1-n0@d0,(n1-n0)@d0,n1@(d1-d0)]),1))
    print('planar separation, first / last (cm)',np.round([100*np.linalg.norm(d) for d in (d0,d1)],1))
    if scores:
        print('scored_scans',len(scores),'median endpoint distance to mapped obstacles, fused / visual (cm)',
              np.round(100*np.median(scores,axis=0),1))
    else:
        print('No scans with enough common known map cells for an endpoint comparison')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('session',type=Path,nargs='+')
    parser.add_argument('--seconds',type=float,default=5.)
    parser.add_argument('--end', type=float, help='end time in Unix seconds (default: first recorded fault)')
    args = parser.parse_args()
    if args.seconds <= 0:
        parser.error('--seconds must be positive')
    for session in args.session:
        compare(session, args.seconds, args.end)
