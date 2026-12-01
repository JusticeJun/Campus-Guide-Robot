"""Planner-only isolated ROS test: no sensors, controller or vehicle processes."""
import json
from pathlib import Path
import signal
import subprocess
import time

import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from geometry_msgs.msg import TransformStamped
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from nav2_msgs.action import ComputePathToPose
from nav2_msgs.srv import GetCostmap
from nav_msgs.msg import OccupancyGrid
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from tf2_ros import StaticTransformBroadcaster
import yaml

from rover_navigation.lidar_navigation import configure_navigation_planning
from rover_navigation.path_validation import path_is_clear


def test_unreachable_budget_then_valid_request_and_static_configuration(monkeypatch, tmp_path):
    # The dashboard's on-demand static planner uses domain 97 on this host.
    monkeypatch.setenv('ROS_DOMAIN_ID', '96')
    monkeypatch.setenv('RMW_IMPLEMENTATION', 'rmw_cyclonedds_cpp')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '0')
    monkeypatch.setenv(
        'CYCLONEDDS_URI',
        '<CycloneDDS><Domain><General><Interfaces>'
        '<NetworkInterface name="lo"/></Interfaces><AllowMulticast>false</AllowMulticast>'
        '</General><Discovery><ParticipantIndex>auto</ParticipantIndex>'
        '<Peers><Peer Address="localhost"/></Peers></Discovery></Domain></CycloneDDS>',
    )
    params = yaml.safe_load((Path(__file__).parents[1]/'config/nav2_rtab.yaml').read_text())
    configure_navigation_planning(params, lidar_obstacles=True)
    planner = params['planner_server']['ros__parameters']['GridBased']
    planner.update(max_planning_time=.15, fallback_total_time=.6)
    cost = params['global_costmap']['global_costmap']['ros__parameters']
    cost['plugins'] = ['static_layer', 'inflation_layer']
    cost['static_layer']['map_topic'] = '/test_static_map'
    config = tmp_path/'planner.yaml'
    config.write_text(yaml.safe_dump({k: params[k] for k in ('planner_server', 'global_costmap')}))
    rclpy.init()
    node = Node('guarded_planner_test')
    log = (tmp_path/'planner.log').open('w')
    process = subprocess.Popen(
        [
            '/opt/ros/humble/lib/nav2_planner/planner_server',
            '--ros-args',
            '--params-file',
            str(config),
        ],
        stdout=log,
        stderr=subprocess.STDOUT,
    )

    def wait(future, seconds=10):
        deadline = time.monotonic()+seconds
        while not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.02)
        assert future.done(), (tmp_path/'planner.log').read_text()[-3000:]
        return future.result()
    try:
        pub = node.create_publisher(
            OccupancyGrid,
            '/test_static_map',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        grid = OccupancyGrid()
        grid.header.frame_id = 'map'
        grid.info.resolution = .05
        grid.info.width = 240
        grid.info.height = 200
        grid.info.origin.orientation.w = 1.
        cells = np.zeros((grid.info.height, grid.info.width), dtype=np.int8)
        cells[:, 100] = 100
        grid.data = cells.ravel().tolist()
        pub.publish(grid)
        tf = StaticTransformBroadcaster(node)
        transform = TransformStamped()
        transform.header.frame_id = 'map'
        transform.child_frame_id = 'base_link'
        transform.transform.translation.x = 2.
        transform.transform.translation.y = 5.
        transform.transform.rotation.w = 1.
        tf.sendTransform(transform)
        lifecycle = node.create_client(ChangeState, '/planner_server/change_state')
        assert lifecycle.wait_for_service(timeout_sec=15)
        for state in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
            request = ChangeState.Request()
            request.transition.id = state
            assert wait(lifecycle.call_async(request), 25).success
        costmap = node.create_client(GetCostmap, '/global_costmap/get_costmap')
        assert costmap.wait_for_service(timeout_sec=5)
        # Wait for the actual planner snapshot, not an arbitrary startup sleep.

        def await_wall(value):
            deadline = time.monotonic()+5
            while time.monotonic() < deadline:
                data = wait(costmap.call_async(GetCostmap.Request())).map
                if (
                    data.metadata.size_x == grid.info.width
                    and data.data[100 * grid.info.width + 100] == value
                ):
                    return
            raise AssertionError('Static map update not received')
        await_wall(254)
        client = ActionClient(node, ComputePathToPose, '/compute_path_to_pose')
        assert client.wait_for_server(timeout_sec=5)
        goal = ComputePathToPose.Goal()
        goal.use_start = True
        goal.planner_id = 'GridBased'
        for pose, x in ((goal.start, 2.), (goal.goal, 10.5)):
            pose.header.frame_id = 'map'
            pose.pose.position.x = x
            pose.pose.position.y = 5.
            pose.pose.orientation.w = 1.
        started = time.monotonic()
        handle = wait(client.send_goal_async(goal))
        result = wait(handle.get_result_async(), 5)
        assert not result.result.path.poses and result.status == 6
        assert time.monotonic()-started < 3.0
        cells[:] = 0
        grid.data = cells.ravel().tolist()
        pub.publish(grid)
        await_wall(0)
        handle = wait(client.send_goal_async(goal))
        result = wait(handle.get_result_async(), 5)
        assert result.status == 4
        assert path_is_clear(
            result.result.path.poses,
            grid,
            json.loads(cost['footprint']),
            cost['footprint_padding'],
        )
        assert max(abs(p.pose.position.y-5.) for p in result.result.path.poses) < .1
        # The failed request's alternate traversal weights must not leak into
        # this request. This open straight route should complete immediately.
        duration = result.result.planning_time
        assert duration.sec+duration.nanosec/1e9 < 1.0
        # Long goals use the corridor search. A real robot's start pose can
        # be sampled before goal acceptance, which must not backdate the plan.
        grid.info.width = 1600
        grid.data = [0] * (grid.info.width * grid.info.height)
        pub.publish(grid)
        await_wall(0)
        goal.start.header.stamp = Time(seconds=1).to_msg()
        goal.goal.pose.position.x = 75.0
        sent = node.get_clock().now()
        handle = wait(client.send_goal_async(goal))
        result = wait(handle.get_result_async(), 5)
        path = result.result.path
        assert result.status == 4 and path.poses
        assert Time.from_msg(path.header.stamp) >= sent
        assert all(pose.header == path.header for pose in path.poses)
        service = node.create_client(SetParameters, '/planner_server/set_parameters')
        assert service.wait_for_service(timeout_sec=5)
        request = SetParameters.Request(
            parameters=[
                Parameter(
                    name='GridBased.cost_penalty',
                    value=ParameterValue(
                        type=ParameterType.PARAMETER_DOUBLE, double_value=3.5
                    ),
                )
            ]
        )
        assert not wait(service.call_async(request)).results[0].successful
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
