"""Read-only camera tracking indicator for the mapping desktop."""

import signal
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rtabmap_msgs.msg import OdomInfo


class TrackingState:
    def __init__(self):
        self.received = None
        self.lost = False
        self.inliers = 0
        self.last_failure = None
        self.failures = 0

    def update(self, lost, inliers, now):
        if lost and not self.lost:
            self.last_failure = now
            self.failures += 1
        self.lost, self.inliers, self.received = lost, inliers, now

    def display(self, now, sample_age=0.):
        if self.received is None:
            return 'waiting', '카메라 추적 수신 대기'
        if self.lost:
            return 'lost', '카메라 추적 실패 · 복구 대기'
        if now-self.received > 1.5 or sample_age > 1.5:
            return 'stale', '카메라 오도메트리 수신 지연'
        if self.inliers <= 0:
            return 'initializing', '카메라 특징점 0 · 초기화 확인 중'
        return 'tracking', '카메라 추적 정상'


class MappingTracking(Node):
    def __init__(self):
        super().__init__('mapping_tracking')
        self.state = TrackingState()
        self.stamp = None
        topic = self.declare_parameter('odom_info_topic', '/vo/odom_info_lite').value
        self.create_subscription(OdomInfo, topic, self.on_info, qos_profile_sensor_data)

    def on_info(self, msg):
        self.state.update(msg.lost, msg.inliers, time.monotonic())
        self.stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def main(args=None):
    # No camera image subscriptions, actions or vehicle command publishers.
    from PyQt5.QtCore import Qt, QTimer
    from PyQt5.QtWidgets import QApplication, QLabel, QVBoxLayout, QWidget

    rclpy.init(args=args)
    node = MappingTracking()
    app = QApplication(sys.argv[:1])
    window = QWidget(flags=Qt.Window | Qt.WindowStaysOnTopHint)
    window.setWindowTitle('매핑 · 카메라 추적')
    window.setStyleSheet('background-color: #ffffff;')
    layout = QVBoxLayout(window)
    title, detail = QLabel(), QLabel()
    layout.addWidget(title)
    layout.addWidget(detail)
    window.resize(530, 112)
    window.move(20, 35)
    colors = {'tracking': '#087f5b', 'lost': '#b42318', 'stale': '#b42318',
              'waiting': '#9a6700', 'initializing': '#9a6700'}
    previous = None

    def refresh():
        nonlocal previous
        if not rclpy.ok():
            app.quit()
            return
        # Drain the small sensor queue without blocking the desktop event loop.
        for _ in range(8):
            rclpy.spin_once(node, timeout_sec=0.)
        now = time.monotonic()
        age = node.get_clock().now().nanoseconds * 1e-9 - node.stamp if node.stamp else 0.
        state, text = node.state.display(now, age)
        title.setText(text)
        title.setStyleSheet(f'font-size: 20px; font-weight: bold; color: {colors[state]};')
        line = f'유효 특징점 {node.state.inliers} · 추적 실패 {node.state.failures}회'
        if node.state.last_failure is not None:
            line += f' · 마지막 실패 {int(now-node.state.last_failure)}초 전'
        if state != 'tracking':
            line += '\n이 표시는 융합 상태와 별개인 카메라 추적 상태입니다.'
        detail.setText(line)
        detail.setStyleSheet('font-size: 13px; color: #333;')
        if state != previous:
            node.get_logger().info(text)
            previous = state

    timer = QTimer()
    timer.timeout.connect(refresh)
    timer.start(100)
    signal.signal(signal.SIGINT, lambda *_: app.quit())
    signal.signal(signal.SIGTERM, lambda *_: app.quit())
    window.show()
    try:
        app.exec_()
    finally:
        timer.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
