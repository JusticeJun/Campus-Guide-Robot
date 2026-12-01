"""Synthetic sensor recording only, in an isolated DDS domain; no vehicle nodes."""
import json
import os
import signal
import subprocess
import sys
import time

import yaml


def test_native_trace_and_rosbag_keep_sensor_command_and_guard_evidence(tmp_path):
    source = r'''
import math,time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist,TransformStamped
from tf2_msgs.msg import TFMessage
from std_msgs.msg import String
from action_msgs.msg import GoalStatusArray,GoalStatus
from rclpy.qos import QoSProfile,DurabilityPolicy
rclpy.init(); n=Node('field_logging_fixture')
scan=n.create_publisher(LaserScan,'/scan_front',10)
odom=n.create_publisher(Odometry,'/odom',10)
cmd=n.create_publisher(Twist,'/cmd_vel_vehicle',10)
tf=n.create_publisher(TFMessage,'/tf',10)
q=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
state=n.create_publisher(String,'/navigation/status',q)
loc=n.create_publisher(String,'/navigation/localization_state',q)
goal=n.create_publisher(GoalStatusArray,'/navigate_through_poses/_action/status',q)
until=time.monotonic()+15
while time.monotonic()<until:
 stamp=n.get_clock().now().to_msg()
 s=LaserScan();s.header.stamp=stamp;s.header.frame_id='laser';s.range_min=.1;s.range_max=8.;s.ranges=[2.]*360;s.angle_min=-math.pi;s.angle_increment=math.pi/180
 scan.publish(s)
 o=Odometry();o.header.stamp=stamp;o.header.frame_id='odom';o.pose.pose.orientation.w=1.;o.twist.twist.linear.x=.4;odom.publish(o)
 c=Twist();c.linear.x=.5;cmd.publish(c)
 t=TransformStamped();t.header.stamp=stamp;t.header.frame_id='map';t.child_frame_id='odom';t.transform.rotation.w=1.;tf.publish(TFMessage(transforms=[t]))
 state.publish(String(data='synthetic_ready'));loc.publish(String(data='{"native_registration":true}'))
 g=GoalStatus();g.goal_info.goal_id.uuid=[1]*16;g.status=2;goal.publish(GoalStatusArray(status_list=[g]))
 rclpy.spin_once(n,timeout_sec=.05)
n.destroy_node();rclpy.shutdown()
'''
    env = dict(os.environ, ROS_DOMAIN_ID='94', ROS_LOCALHOST_ONLY='1')
    processes = []
    handles = []

    def start(name, cmd):
        handle = (tmp_path/f'{name}.log').open('w')
        handles.append(handle)
        process = subprocess.Popen(cmd, env=env, stdout=handle, stderr=subprocess.STDOUT,
                                   start_new_session=True)
        processes.append(process)
        return process

    try:
        start('fixture', [sys.executable, '-c', source])
        trace = start(
            'trace',
            [
                sys.executable,
                '-c',
                'from rover_navigation.drive_trace_node import main;main()',
                '--ros-args',
                '-p',
                f'directory:={tmp_path}/trace',
                '-p',
                f'session:={tmp_path}',
            ],
        )
        bag = start('bag', [sys.executable, '-m', 'rover_navigation.field_bag',
                    '--directory', str(tmp_path), '--', 'ros2', 'bag', 'record',
                            '--include-hidden-topics', '--storage-preset-profile', 'resilient',
                            '--max-bag-duration', '3', '-o', str(tmp_path/'bag'),
                            '/scan_front', '/odom', '/cmd_vel_vehicle', '/tf',
                            '/navigation/status', '/navigation/localization_state',
                            '/navigate_through_poses/_action/status'])
        deadline = time.monotonic()+12.
        while time.monotonic() < deadline:
            assert trace.poll() is None, (tmp_path/'trace.log').read_text()
            assert bag.poll() is None, (tmp_path/'bag.log').read_text()
            files = list((tmp_path/'trace').glob('trace.*.jsonl'))
            if files and any('synthetic_ready' in p.read_text()
                             for p in files) and len(list((tmp_path/'bag').glob('*.db3'))) >= 2:
                break
            time.sleep(.1)
        else:
            raise AssertionError('Recording did not receive synthetic topics in time')
    finally:
        for process in reversed(processes):
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=20.)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()
        for handle in handles:
            handle.close()
    records = [json.loads(line) for p in (tmp_path/'trace').glob('trace.*.jsonl')
               for line in p.read_text().splitlines()]
    assert any((r.get('samples', {}).get('/cmd_vel_vehicle')
               or {}).get('vx') == .5 for r in records)
    assert any((r.get('samples', {}).get('/scan_front')
               or {}).get('valid') == 360 for r in records)
    assert any((r.get('samples', {}).get('/navigate_through_poses/_action/status')
               or {}).get('goals') for r in records)
    metadata = yaml.safe_load((tmp_path/'bag/metadata.yaml').read_text()
                              )['rosbag2_bagfile_information']
    counts = {x['topic_metadata']['name']: x['message_count']
              for x in metadata['topics_with_message_count']}
    for topic in (
        '/scan_front',
        '/odom',
        '/cmd_vel_vehicle',
        '/tf',
        '/navigation/localization_state',
        '/navigate_through_poses/_action/status',
    ):
        assert counts.get(topic, 0) > 0, counts
    assert json.loads((tmp_path/'bag_status.json').read_text())['state'] == 'stopped'
