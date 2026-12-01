"""Navigation-only map: preserve obstacles and block unmapped ground."""

import math

import cv2
import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile


def buffered_cells(data, width, height, resolution, margin):
    """
    Repair single-cell gaps, block remaining unknown, then optionally buffer obstacles.

    A one-cell guard covers rasterization of the requested radial margin.
    Work is uint8/int8, not a full floating-point distance transform.
    """
    if (width <= 0 or height <= 0 or len(data) != width * height
            or not math.isfinite(resolution) or resolution <= 0
            or not math.isfinite(margin) or margin < 0):
        raise ValueError('Invalid static map geometry or clearance')
    source = np.asarray(data, dtype=np.int8).reshape(height, width)
    cells = source.copy()
    if resolution <= 0.05 + 1e-9 and width >= 3 and height >= 3:
        # Single pass on the ORIGINAL map: never grow free space iteratively.
        # Six free neighbours admit one-cell seams, but not 2x2 holes or
        # boundaries of broad unknown regions. Any adjacent occupancy vetoes
        # repair. Use byte-sized images rather than component label maps.
        # Bound scratch memory on campus-scale maps. Neighbours across every
        # band boundary are always read from the same untouched input.
        rows_per_band = 128
        for row in range(1, height - 1, rows_per_band):
            end = min(row + rows_per_band, height - 1)
            interior = source[row:end, 1:-1]
            free_count = np.zeros(interior.shape, dtype=np.uint8)
            occupied = np.zeros(interior.shape, dtype=bool)
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    if dx or dy:
                        neighbour = source[row + dy:end + dy, 1 + dx:width - 1 + dx]
                        free_count += neighbour == 0
                        occupied |= neighbour > 0
            repair = (interior < 0) & (free_count >= 6) & ~occupied
            output_interior = cells[row:end, 1:-1]
            output_interior[repair] = 0
    cells[cells < 0] = 100  # A horizontal laser ray does not prove traversable ground.
    if margin == 0:
        return cells
    radius = math.ceil(margin / resolution - 1e-9) + 1
    yy, xx = np.ogrid[-radius:radius + 1, -radius:radius + 1]
    kernel = (xx * xx + yy * yy <= radius * radius).astype(np.uint8)
    marked = cv2.dilate((cells >= 100).astype(np.uint8), kernel)
    cells[marked != 0] = 100
    return cells


class StaticClearance(Node):
    def __init__(self):
        super().__init__('static_clearance')
        cv2.setNumThreads(1)
        self.margin = float(self.declare_parameter('extra_margin_m', 0.0).value)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher = self.create_publisher(
            OccupancyGrid, '/navigation/static_clearance_map', qos)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, qos)

    def on_map(self, msg):
        try:
            cells = buffered_cells(msg.data, msg.info.width, msg.info.height,
                                   msg.info.resolution, self.margin)
        except ValueError as exc:
            self.get_logger().error(str(exc))
            return
        output = OccupancyGrid()
        output.header, output.info = msg.header, msg.info
        output.data.frombytes(cells)
        self.publisher.publish(output)
        self.get_logger().info(
            f'Known-space navigation map ready; extra obstacle margin: {self.margin:.2f} m')


def main(args=None):
    rclpy.init(args=args)
    node = StaticClearance()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
