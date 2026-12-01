"""Exercise the loaded camera preview component with synthetic RGB images."""

import math
import signal
import subprocess
import time

from composition_interfaces.srv import LoadNode
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image


def test_preview_preserves_rgb_source_at_two_hz_and_recovers(monkeypatch, tmp_path):
    monkeypatch.setenv('ROS_DOMAIN_ID', '93')
    monkeypatch.setenv('RMW_IMPLEMENTATION', 'rmw_cyclonedds_cpp')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '0')
    monkeypatch.setenv(
        'CYCLONEDDS_URI',
        '<CycloneDDS><Domain><General><Interfaces>'
        '<NetworkInterface name="lo"/></Interfaces>'
        '<AllowMulticast>false</AllowMulticast></General>'
        '<Discovery><ParticipantIndex>auto</ParticipantIndex>'
        '<Peers><Peer Address="localhost"/></Peers></Discovery>'
        '</Domain></CycloneDDS>',
    )
    log_path = tmp_path / 'camera_preview.log'
    log = log_path.open('w')
    process = subprocess.Popen(
        ['/opt/ros/humble/lib/rclcpp_components/component_container_mt',
         '--ros-args', '-r', '__node:=preview_test_container'],
        stdout=log, stderr=subprocess.STDOUT,
    )
    rclpy.init()
    node = Node('synthetic_camera_preview_test')
    raw_topic = '/preview_test/image'
    compressed_topic = raw_topic + '/compressed'
    source = node.create_publisher(Image, raw_topic, 1)
    received = []
    node.create_subscription(
        CompressedImage, compressed_topic,
        lambda msg: received.append((time.monotonic(), msg)),
        qos_profile_sensor_data,
    )
    valid_headers = set()
    height, width = 480, 848
    colors = np.array(
        [(240, 20, 20), (20, 220, 30), (15, 30, 240), (230, 230, 230)],
        dtype=np.uint8,
    )
    rgb = np.empty((height, width, 3), dtype=np.uint8)
    rgb[:height // 2, :width // 2] = colors[0]
    rgb[:height // 2, width // 2:] = colors[1]
    rgb[height // 2:, :width // 2] = colors[2]
    rgb[height // 2:, width // 2:] = colors[3]
    rgb_data = rgb.tobytes()
    float_data = np.zeros((height, width), dtype=np.float32).tobytes()

    def diagnostics():
        return log_path.read_text()[-3000:]

    def header_key(msg):
        return (msg.header.stamp.sec, msg.header.stamp.nanosec,
                msg.header.frame_id)

    def pump(duration, encoding=None):
        end, next_publish = time.monotonic() + duration, 0.0
        while time.monotonic() < end:
            now = time.monotonic()
            if encoding is not None and now >= next_publish:
                msg = Image()
                msg.header.stamp = node.get_clock().now().to_msg()
                msg.header.frame_id = 'synthetic_camera_color_optical_frame'
                msg.height, msg.width = height, width
                msg.encoding = encoding
                msg.step = width * (3 if encoding == 'rgb8' else 4)
                msg.data = rgb_data if encoding == 'rgb8' else float_data
                if encoding == 'rgb8':
                    valid_headers.add(header_key(msg))
                source.publish(msg)
                next_publish = now + 1.0 / 30.0
            rclpy.spin_once(node, timeout_sec=0.005)
        assert process.poll() is None, diagnostics()

    try:
        loader = node.create_client(
            LoadNode, '/preview_test_container/_container/load_node')
        assert loader.wait_for_service(timeout_sec=5.0), diagnostics()
        request = LoadNode.Request()
        request.package_name = 'rover_camera'
        request.plugin_name = 'rover_camera::CompressedPreview'
        request.node_name = 'camera_preview'
        request.parameters = [
            Parameter('image_topic', value=raw_topic).to_parameter_msg(),
            Parameter('compressed_topic', value=compressed_topic).to_parameter_msg(),
        ]
        request.extra_arguments = [
            Parameter('use_intra_process_comms', value=True).to_parameter_msg(),
        ]
        future = loader.call_async(request)
        deadline = time.monotonic() + 5.0
        while not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.02)
        assert future.done(), diagnostics()
        result = future.result()
        assert result.success, (result.error_message, diagnostics())
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            if (source.get_subscription_count() > 0
                    and node.count_publishers(compressed_topic) > 0):
                break
            pump(0.02)
        assert source.get_subscription_count() > 0, diagnostics()
        assert node.count_publishers(compressed_topic) > 0, diagnostics()

        # A 30 Hz RGB camera must produce a bounded 2 Hz JPEG stream, using
        # the launch defaults rather than a test-only rate or quality setting.
        duration = 2.6
        pump(duration, 'rgb8')
        assert 4 <= len(received) <= math.ceil(duration * 2), diagnostics()
        arrivals = [arrival for arrival, _ in received]
        intervals = [b - a for a, b in zip(arrivals, arrivals[1:])]
        assert min(intervals) > 0.35, intervals
        rate = (len(arrivals) - 1) / (arrivals[-1] - arrivals[0])
        assert 1.5 < rate < 2.5, rate

        # Allow the last queued source frame to be encoded once. A stopped
        # camera must not acquire a fresh timestamp or repeat that old frame.
        pump(0.7)
        stopped_count = len(received)
        pump(0.7)
        assert len(received) == stopped_count, diagnostics()
        headers = [header_key(msg) for _, msg in received]
        assert len(set(headers)) == len(headers), headers

        # This is a valid float image layout, but not a color JPEG input.
        # Conversion failure must leave the component alive and able to resume.
        pump(0.7, '32FC1')
        assert len(received) == stopped_count, diagnostics()
        pump(0.8, 'rgb8')
        assert len(received) > stopped_count, diagnostics()

        for _, msg in received:
            assert header_key(msg) in valid_headers
            assert 'jpeg' in msg.format.lower(), msg.format
            decoded = cv2.imdecode(
                np.frombuffer(msg.data, dtype=np.uint8), cv2.IMREAD_COLOR)
            assert decoded is not None
            assert decoded.shape == (height, width, 3)
            for color, (row, col) in zip(
                colors,
                [(height // 4, width // 4), (height // 4, 3 * width // 4),
                 (3 * height // 4, width // 4),
                 (3 * height // 4, 3 * width // 4)],
            ):
                actual_bgr = decoded[row - 8:row + 8, col - 8:col + 8].mean((0, 1))
                assert np.allclose(actual_bgr, color[::-1], atol=15), actual_bgr
    finally:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.terminate()
            process.wait(timeout=5)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        log.close()
