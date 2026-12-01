"""Finite front-lidar returns projected using the transform at acquisition time."""
import math


def map_returns(scan, transform, limit=360):
    q = transform.rotation
    a, b = 1 - 2*(q.y*q.y + q.z*q.z), 2*(q.x*q.y - q.z*q.w)
    c, d = 2*(q.x*q.y + q.z*q.w), 1 - 2*(q.x*q.x + q.z*q.z)
    tx, ty = transform.translation.x, transform.translation.y
    if not all(map(math.isfinite, (a, b, c, d, tx, ty))):
        return []
    points = []
    for i, dist in enumerate(scan.ranges):
        if not math.isfinite(dist) or not scan.range_min <= dist <= scan.range_max or dist <= 0:
            continue
        angle = scan.angle_min + i * scan.angle_increment
        x, y = dist * math.cos(angle), dist * math.sin(angle)
        points.append([round(tx + a*x + b*y, 3), round(ty + c*x + d*y, 3)])
    if len(points) > limit:
        return [points[i*(len(points)-1)//(limit-1)] for i in range(limit)]
    return points


def recent_overlay(scans, buffer, now_ns, previous):
    from rclpy.time import Time
    from tf2_ros import TransformException
    for scan in reversed(tuple(scans)):
        stamp = Time.from_msg(scan.header.stamp)
        if not 0 <= now_ns - stamp.nanoseconds <= 750_000_000:
            continue
        if previous and previous['stamp_ns'] == stamp.nanoseconds:
            return previous
        try:
            tf = buffer.lookup_transform('map', scan.header.frame_id, stamp)
        except TransformException:
            continue
        return {'stamp_ns':stamp.nanoseconds, 'points':map_returns(scan, tf.transform)}
    return None
