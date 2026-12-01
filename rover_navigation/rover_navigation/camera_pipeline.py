"""Share full RGB-D with VO inside one process without image DDS bursts."""

from pathlib import Path
import re

import yaml
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue

from rover_navigation.rtab_runtime import odometry_spec


def _camera_value(name, value):
    if not isinstance(value, str):
        return value
    # Device IDs and profiles must stay strings even when they look numeric.
    if name in ('serial_no', 'usb_port_id', 'device_type', 'json_file_path',
                'camera_name', 'camera_namespace', 'base_frame_id', 'tf_prefix',
                'rosbag_filename') or name.endswith(('_profile', '_format')):
        return ParameterValue('' if value == "''" else value, value_type=str)
    if value.lower() in ('true', 'false'):
        return value.lower() == 'true'
    if re.fullmatch(r'[+-]?[0-9]+', value):
        return int(value)
    if re.fullmatch(r'[+-]?(?:[0-9]+\.[0-9]*|[0-9]*\.[0-9]+)', value):
        return float(value)
    return ParameterValue(value, value_type=str)


def typed_camera_parameters(camera):
    """Match rs_launch's camera values followed by its flat config-file override."""
    layers = [{name: _camera_value(name, value) for name, value in camera.items()
               if name not in ('config_file', 'output', 'log_level')}]
    config_file = camera.get('config_file', "''")
    if config_file and config_file != "''":
        overrides = yaml.safe_load(Path(config_file).read_text()) or {}
        layers.append({name: _camera_value(name, value)
                       for name, value in overrides.items()})
    return layers


def odometry_component_parameters(spec):
    """Apply the process's final RTAB argv overrides as ROS string parameters."""
    parameters = dict(spec['parameters'])
    tokens = iter(spec['arguments'])
    for token in tokens:
        if not token.startswith('--') or '/' not in token:
            raise ValueError('Unsupported composable VO argument: ' + token)
        if '=' in token:
            key, value = token[2:].split('=', 1)
        else:
            key = token[2:]
            value = next(tokens, None)
            if value is None or value.startswith('--'):
                raise ValueError('Missing value for VO argument: ' + token)
        # RTAB declares its core parameters as strings, including bools/numbers.
        parameters[key] = ParameterValue(value, value_type=str)
    return parameters


def camera_vo_container(runtime, *, fused=True, camera_auto_reset=True):
    """
    Return composed camera/VO and optional IMU filter actions; caller owns mount TF.

    Camera images stay inside this process for VO and web JPEG encoding. Only
    throttled JPEGs leave it for the web; source RGB-D and VO policy are preserved.
    """
    camera = runtime['camera']
    spec = odometry_spec(runtime['profile'], runtime['rtabmap'], fused=fused,
                         camera_auto_reset=camera_auto_reset)
    components = [
        ComposableNode(
            package='realsense2_camera',
            plugin='realsense2_camera::RealSenseNodeFactory',
            name=str(camera.get('camera_name', 'camera')),
            namespace=str(camera.get('camera_namespace', 'camera')),
            # Match rs_launch defaults. The component otherwise opens two IR
            # streams at 30 Hz even with a 15 Hz depth profile.
            parameters=[{'enable_infra1': False, 'enable_infra2': False},
                        *typed_camera_parameters(camera)],
            extra_arguments=[{'use_intra_process_comms': True}]),
        ComposableNode(
            package='rtabmap_odom', plugin='rtabmap_odom::RGBDOdometry',
            name='rgbd_odometry', namespace=spec['namespace'],
            parameters=[odometry_component_parameters(spec)],
            remappings=spec['remappings'],
            extra_arguments=[{'use_intra_process_comms': True}]),
        # RealSense's native intra-process publisher has no image_transport
        # compressed output. Encode web frames here without full RGB DDS bursts.
        ComposableNode(
            package='rover_camera', plugin='rover_camera::CompressedPreview',
            name='camera_preview', namespace='camera',
            parameters=[{
                'image_topic': runtime['profile']['rgb_topic'],
                'compressed_topic': runtime['profile']['rgb_topic'] + '/compressed',
            }],
            extra_arguments=[{'use_intra_process_comms': True}]),
    ]
    actions = [ComposableNodeContainer(
        name='camera_vo_container', namespace='', package='rclcpp_components',
        executable='component_container_mt',
        output=str(camera.get('output', 'screen')),
        arguments=['--ros-args', '--log-level', str(camera.get('log_level', 'info'))],
        composable_node_descriptions=components)]
    if 'imu_filter' in runtime:
        config = runtime['imu_filter']
        actions.append(Node(
            package='imu_filter_madgwick', executable='imu_filter_madgwick_node',
            name='camera_imu_filter', output='screen',
            parameters=[{key: config[key]
                         for key in ('use_mag', 'world_frame', 'publish_tf')}],
            remappings=[('imu/data_raw', config['raw_topic']),
                        ('imu/data', config['output_topic'])]))
    return actions
