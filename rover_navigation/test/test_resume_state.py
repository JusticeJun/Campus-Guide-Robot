"""AI handoff is not a blanket bypass for unknown or moved robot positions."""
import copy
import math
import time
from types import SimpleNamespace

import pytest
import yaml
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from rclpy.time import Time
from tf2_msgs.msg import TFMessage

from rover_navigation.resume_state import boot_id, claim_resume, scan_signature, scans_agree
from rover_navigation.startup_pose import map_identity
from rover_navigation.localization_guard_node import LocalizationGuard


def room_scan(count=96):
    msg = LaserScan()
    msg.header.frame_id = 'laser'
    msg.angle_min, msg.angle_increment = -1.7, 3.4/(count-1)
    msg.range_min, msg.range_max = .15, 8.
    for i in range(count):
        a = msg.angle_min+i*msg.angle_increment
        c, s = math.cos(a), math.sin(a)
        msg.ranges.append(min((5/c if c > 0 else -3/c) if abs(c) > 1e-8 else math.inf,
                              (3/s if s > 0 else -2/s) if abs(s) > 1e-8 else math.inf))
    return msg


@pytest.fixture
def checkpoint(tmp_path):
    db, grid, saved = (tmp_path/name for name in ('map.db', 'map.yaml', 'ai_resume_pose.yaml'))
    db.write_bytes(b'master map')
    grid.write_text('image: map.pgm\nresolution: .05\n')
    data = dict(enabled=True, frame_id='map', base_frame_id='base_link',
                source=map_identity(db, grid), pose=[10., 20., 0., 0., 0., .3],
                resume_version=1, boot_id=boot_id(), captured_monotonic=time.monotonic(),
                expires_at=time.time()+1800, stationary_verified=True, distance_budget_m=30.,
                scan=scan_signature(room_scan()))
    saved.write_text(yaml.safe_dump(data))
    return db, grid, saved, data


def test_claim_is_single_use_and_retains_original_map_pose(checkpoint):
    db, grid, saved, data = checkpoint
    assert claim_resume(saved, db, grid) == data
    assert claim_resume(saved, db, grid) == {}
    assert saved.with_suffix('.consumed.yaml').is_file()


@pytest.mark.parametrize('change', ['boot', 'age', 'future',
                         'map', 'db', 'frame', 'scan', 'budget', 'disabled'])
def test_invalid_handoff_cannot_authorize_resume(checkpoint, change):
    db, grid, saved, data = checkpoint
    if change == 'boot':
        data['boot_id'] = 'previous boot'
    if change == 'age':
        data['captured_monotonic'] -= 1801
    if change == 'future':
        data['captured_monotonic'] += 60
    if change == 'map':
        grid.write_text('another map')
    if change == 'db':
        db.write_bytes(b'updated source DB')
    if change == 'frame':
        data['base_frame_id'] = 'camera_link'
    if change == 'scan':
        data['scan']['ranges'] = [None]*96
    if change == 'budget':
        data['distance_budget_m'] = 31.
    if change == 'disabled':
        data['enabled'] = False
    saved.write_text(yaml.safe_dump(data))
    assert claim_resume(saved, db, grid) == {}
    assert not saved.exists()


def test_scan_allows_small_noise_and_rejects_movement_missing_geometry_and_parallel_walls():
    reference = scan_signature(room_scan())
    current = copy.deepcopy(reference)
    current['ranges'] = [
        r + 0.02 * math.sin(i) if r is not None else None
        for i, r in enumerate(current['ranges'])
    ]
    assert scans_agree(reference, current)
    current['ranges'] = [r+.25 if r is not None else None for r in reference['ranges']]
    assert not scans_agree(reference, current)
    current['ranges'] = [None]*60+reference['ranges'][60:]
    assert not scans_agree(reference, current)
    corridor = copy.deepcopy(reference)
    corridor['ranges'] = [abs(2/math.sin(a)) if abs(math.sin(a))
                          > .25 else None for a in corridor['angles']]
    assert not scans_agree(corridor, corridor)
    circle = copy.deepcopy(reference)
    circle['ranges'] = [3.]*96
    assert not scans_agree(circle, circle)


def test_driver_ray_count_changes_do_not_look_like_motion():
    assert scans_agree(scan_signature(room_scan(720)), scan_signature(room_scan(731)))


def resume_guard(data, monkeypatch):
    node = object.__new__(LocalizationGuard)
    clock = [100.]
    monkeypatch.setattr(
        'rover_navigation.localization_guard_node.time.monotonic', lambda: clock[0]
    )
    data = copy.deepcopy(data)
    data['captured_monotonic'] = 90.
    node.resume_checkpoint = data
    node.resume_active = node.native_localization_initialized = False
    node.resume_scan_since = node.resume_last_scan_stamp = None
    node.resume_scan_count = 0
    node.odom = Odometry()
    tf = TransformStamped()
    tf.transform.translation.x, tf.transform.translation.y = data['pose'][:2]
    tf.transform.rotation.z, tf.transform.rotation.w = math.sin(.3/2), math.cos(.3/2)
    node.tf_buffer = SimpleNamespace(lookup_transform=lambda *args: tf)
    node.fresh = lambda *args, **kwargs: True
    node.tracking_health_reason = lambda: ''
    node.get_logger = lambda: SimpleNamespace(info=lambda text: None)
    return node, clock, tf


def test_live_stationary_scan_restores_pose_without_native_registration(checkpoint, monkeypatch):
    node, clock, tf = resume_guard(checkpoint[3], monkeypatch)
    scan = room_scan()
    for i in range(4):
        clock[0] = 100.+.2*i
        scan.header.stamp.nanosec = 100000000*i
        node.resume_scan_callback(scan)
    assert node.resume_active
    assert not node.native_localization_initialized  # No fabricated RTAB event.


@pytest.mark.parametrize('bad', ['moving', 'pose', 'tracking',
                         'stale', 'repeated_stamp', 'changed_scan'])
def test_live_validation_cannot_be_bypassed_by_a_valid_saved_file(checkpoint, monkeypatch, bad):
    node, clock, tf = resume_guard(checkpoint[3], monkeypatch)
    if bad == 'moving':
        node.odom.twist.twist.linear.x = .1
    if bad == 'pose':
        tf.transform.translation.x += .5
    if bad == 'tracking':
        node.tracking_health_reason = lambda: 'visual_odometry_lost'
    if bad == 'stale':
        node.fresh = lambda *a, **k: False
    scan = room_scan()
    if bad == 'changed_scan':
        scan.ranges = [r+.3 for r in scan.ranges]
    for i in range(5):
        clock[0] = 100.+i*.2
        scan.header.stamp.nanosec = 0 if bad == 'repeated_stamp' else 100000000*i
        node.resume_scan_callback(scan)
    assert not node.resume_active


def test_large_map_correction_stops_even_after_native_localization():
    node = object.__new__(LocalizationGuard)
    node.get_clock = lambda: SimpleNamespace(now=lambda: Time(seconds=13.1))
    node.ever_ready = True
    node.odom = Odometry()
    node.odom.pose.pose.position.x = 100.  # Small yaw at far origin can be a large jump.
    node.tf_parent_conflict = node.invalid_tf = node.latched = False
    node.invalid_tf_frames = set()
    stopped = []
    node.ready_pub = node.publisher = SimpleNamespace(publish=stopped.append)
    node.tick = lambda: None
    tf = TransformStamped()
    tf.header.frame_id, tf.child_frame_id = 'map', 'odom'
    tf.transform.rotation.w = 1.
    node.tf_callback(TFMessage(transforms=[tf]))
    moved = copy.deepcopy(tf)
    moved.transform.rotation.z, moved.transform.rotation.w = math.sin(.02/2), math.cos(.02/2)
    node.tf_callback(TFMessage(transforms=[moved]))
    assert node.latched and len(stopped) == 2
    assert stopped[-1].linear.x == 0
