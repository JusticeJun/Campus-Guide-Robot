"""Conservative raster footprint check for the published static route map."""

import json
import math
import struct

import numpy as np


def apply_obstacle_clearance(parameters, *, lidar_obstacles=False):
    """
    Apply the same clearance to old map snapshots and current Nav2 config.

    Body + 0.15 m requested clearance + 0.05 m raster margin. Stored
    and live obstacles share this footprint; no additional stored-map dilation.
    Inflation outside that envelope is a soft route preference.
    This is map-space clearance, not a bound on localization/tracking error.
    """
    costmaps = [parameters[n][n]['ros__parameters']
                for n in ('local_costmap', 'global_costmap')]
    # Apply the same 15 cm clearance + one grid cell to old snapshots too.
    padding = 0.20
    for costmap_name, costmap in zip(('local_costmap', 'global_costmap'), costmaps):
        costmap['footprint_padding'] = padding
        costmap['static_layer']['map_topic'] = '/navigation/static_clearance_map'
        layer = costmap['inflation_layer']
        # Cover the padded circumscribed radius for Smac's fast collision test,
        # with an additional soft-cost band outside it.
        polygon = json.loads(costmap['footprint'])
        radius = max(math.hypot(abs(x) + padding, abs(y) + padding) for x, y in polygon)
        layer['inflation_radius'] = max(float(layer.get('inflation_radius', 0)),
                                        1.5, radius + 0.2)
        for name in costmap.get('plugins', []):
            config = costmap.get(name, {})
            if config.get('plugin') in ('nav2_costmap_2d::ObstacleLayer',
                                        'nav2_costmap_2d::VoxelLayer'):
                # Keep planner and controller observation clearing consistent.
                # StaticLayer obstacles are never cleared by this operation;
                # fresh close returns remain in the independent scan monitor.
                config['footprint_clearing_enabled'] = lidar_obstacles
    planner = parameters['planner_server']['ros__parameters']
    for name in planner.get('planner_plugins', []):
        config = planner.get(name, {})
        if config.get('plugin') in ('nav2_smac_planner/SmacPlannerHybrid',
                                    'ackermann_planner/GuardedHybrid'):
            config['cost_penalty'] = max(3.0, float(config.get('cost_penalty', 2.0)))


def shared_footprint(parameters):
    """Require one base frame, polygon and padding for both costmaps and guard."""
    footprints = []
    for name in ('local_costmap', 'global_costmap'):
        config = parameters[name][name]['ros__parameters']
        polygon = json.loads(config['footprint'])
        padding = config.get('footprint_padding', 0.01)
        if (
            config['robot_base_frame'] != 'base_link'
            or len(polygon) < 3
            or any(
                len(point) != 2 or not all(math.isfinite(v) for v in point) for point in polygon
            )
            or not math.isfinite(padding)
            or padding < 0
        ):
            raise ValueError('Invalid base_link footprint or padding')
        footprints.append((polygon, padding))
    if footprints[0] != footprints[1]:
        raise ValueError('Local/global costmaps must use identical footprint and padding')
    return footprints[0]


def path_is_clear(poses, grid, footprint, padding):
    """Check interpolated bounding rectangles, including unknown and map edges."""
    if not poses or grid is None:
        return False
    info = grid.info
    cells = np.asarray(grid.data).reshape(info.height, info.width)
    # Bounding rectangle contains even a non-rectangular supplied footprint.
    fx, fy = zip(*footprint)
    cell_margin = info.resolution / math.sqrt(2)
    xmin, xmax = min(fx) - padding - cell_margin, max(fx) + padding + cell_margin
    ymin, ymax = min(fy) - padding - cell_margin, max(fy) + padding + cell_margin
    radius = max(math.hypot(x, y) for x in (xmin, xmax) for y in (ymin, ymax))
    ox, oy = info.origin.position.x, info.origin.position.y
    previous = None
    for item in poses:
        if item.header.frame_id not in ('', 'map'):
            return False
        p, q = item.pose.position, item.pose.orientation
        if not all(math.isfinite(v) for v in (p.x, p.y, q.x, q.y, q.z, q.w)):
            return False
        if abs(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w - 1) > 0.01:
            return False
        current = (
            p.x,
            p.y,
            math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)),
        )
        previous = previous or current
        dx, dy = current[0] - previous[0], current[1] - previous[1]
        da = math.atan2(math.sin(current[2] - previous[2]), math.cos(current[2] - previous[2]))
        steps = max(
            1, math.ceil(math.hypot(dx, dy) / (info.resolution / 2)), math.ceil(abs(da) / 0.1)
        )
        for step in range(steps + 1):
            f = step / steps
            x, y, yaw = previous[0] + f * dx, previous[1] + f * dy, previous[2] + f * da
            c0 = math.floor((x - radius - ox) / info.resolution)
            c1 = math.floor((x + radius - ox) / info.resolution)
            r0 = math.floor((y - radius - oy) / info.resolution)
            r1 = math.floor((y + radius - oy) / info.resolution)
            if c0 < 0 or r0 < 0 or c1 >= info.width or r1 >= info.height:
                return False
            # Only nonzero cells (occupied or unknown) can invalidate the footprint.
            rows, cols = np.nonzero(cells[r0:r1 + 1, c0:c1 + 1])
            if not rows.size:
                continue
            wx = ox + (c0 + cols + 0.5) * info.resolution - x
            wy = oy + (r0 + rows + 0.5) * info.resolution - y
            bx = math.cos(yaw) * wx + math.sin(yaw) * wy
            by = -math.sin(yaw) * wx + math.cos(yaw) * wy
            inside = (bx >= xmin) & (bx <= xmax) & (by >= ymin) & (by <= ymax)
            if np.any(inside):
                return False
        previous = current
    return True


def valid_native_plan(msg):
    """Nav2 checks collision/footprint; retain frame and numeric validity here."""
    if msg.header.frame_id != 'map' or not msg.poses:
        return False
    for item in msg.poses:
        p, q = item.pose.position, item.pose.orientation
        if (
            item.header.frame_id not in ('', 'map')
            or not all(math.isfinite(v) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w))
            or abs(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w - 1.0) >= 0.01
        ):
            return False
    return True


def read_native_plan(data):
    """Validate the Humble CDR1 Path directly, without allocating thousands of ROS objects."""
    from std_msgs.msg import Header

    if data[:2] not in (b'\x00\x01', b'\x00\x00'):
        # Delegate other serializations to the installed ROS middleware.
        from nav_msgs.msg import Path
        from rclpy.serialization import deserialize_message
        msg = deserialize_message(data, Path)
        return msg.header, valid_native_plan(msg)
    endian = '<' if data[1] else '>'
    payload = memoryview(data)[4:]  # CDR alignment starts after the encapsulation.
    sec, nsec, length = struct.unpack_from(endian + 'iII', payload)
    header = Header()
    if nsec >= 1_000_000_000 or sec < 0:
        raise ValueError('invalid path timestamp')
    header.stamp.sec, header.stamp.nanosec = sec, nsec
    if length != 4 or payload[12:16] != b'map\0':
        return header, False
    header.frame_id = 'map'
    count, = struct.unpack_from(endian + 'I', payload, 16)
    offset = 20
    pose = struct.Struct(endian + '7d')
    frame_length = struct.Struct(endian + 'I')
    for _ in range(count):
        # PoseStamped consists of an 8-byte stamp, a CDR string and seven doubles.
        size, = frame_length.unpack_from(payload, offset + 8)
        offset += 12
        if not (size == 1 and payload[offset:offset+1] == b'\0' or
                size == 4 and payload[offset:offset+4] == b'map\0'):
            return header, False
        offset = (offset + size + 7) & ~7
        values = pose.unpack_from(payload, offset)
        x, y, z, w = values[3:]
        if not all(map(math.isfinite, values)) or abs(x*x+y*y+z*z+w*w-1.) >= .01:
            return header, False
        offset += pose.size
    return header, count > 0
