"""Validate composed camera/VO load requests without opening camera hardware."""

from copy import deepcopy
from pathlib import Path

import pytest
import yaml
from launch import LaunchContext
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.actions.load_composable_nodes import get_composable_node_load_request
from launch_ros.utilities import evaluate_parameters, normalize_parameters
from rclpy.parameter import parameter_value_to_python

from rover_navigation.camera_pipeline import (
    camera_vo_container, odometry_component_parameters, typed_camera_parameters,
)
from rover_navigation.rtab_runtime import odometry_spec

ROOT = Path(__file__).resolve().parents[1]


def runtime():
    return yaml.safe_load((ROOT / 'config/rtab_runtime.yaml').read_text())


def parameter_layers(layers):
    evaluated = evaluate_parameters(LaunchContext(), normalize_parameters(layers))
    return {name: value for layer in evaluated for name, value in layer.items()}


def load_requests(actions):
    container = actions[0]
    assert isinstance(container, ComposableNodeContainer)
    # Humble exposes no public accessor for descriptions before execution.
    components = container._ComposableNodeContainer__composable_node_descriptions
    return [get_composable_node_load_request(component, LaunchContext())
            for component in components]


def values(parameters):
    return {parameter.name: parameter_value_to_python(parameter.value)
            for parameter in parameters}


def test_camera_types_and_flat_file_overrides_preserve_device_ids(tmp_path):
    config = tmp_path / 'camera.yaml'
    config.write_text(yaml.safe_dump({
        'depth_module.frames_queue_size': 2,
        'enable_sync': False,
        'serial_no': '1234567890',
    }))
    camera = {
        'enable_sync': 'true', 'align_depth.enable': 'true',
        'gyro_fps': '200', 'unite_imu_method': '2',
        'tf_publish_rate': '0.0', 'rgb_camera.color_profile': '1280x720x15',
        'serial_no': '000123', 'usb_port_id': '2', 'json_file_path': "''",
        'rgb_camera.color_format': 'RGB8', 'config_file': str(config),
        'output': 'log', 'log_level': 'warn',
    }
    before = deepcopy(camera)
    parameters = parameter_layers(typed_camera_parameters(camera))
    assert parameters['enable_sync'] is False
    assert parameters['align_depth.enable'] is True
    assert parameters['gyro_fps'] == 200 and type(parameters['gyro_fps']) is int
    assert parameters['unite_imu_method'] == 2
    assert parameters['tf_publish_rate'] == 0.0
    assert parameters['rgb_camera.color_profile'] == '1280x720x15'
    assert parameters['serial_no'] == '1234567890'
    assert parameters['usb_port_id'] == '2'
    assert parameters['json_file_path'] == ''
    assert parameters['rgb_camera.color_format'] == 'RGB8'
    assert parameters['depth_module.frames_queue_size'] == 2
    assert not {'output', 'log_level', 'config_file'} & parameters.keys()
    assert camera == before
    assert parameter_layers(typed_camera_parameters({'serial_no': '000123'})) == {
        'serial_no': '000123'}


@pytest.mark.parametrize('camera_auto_reset,expected_countdown', [(True, '2'), (False, '0')])
def test_composed_vo_retains_final_process_overrides_and_snapshot(
        tmp_path, camera_auto_reset, expected_countdown):
    source = runtime()
    source['rtabmap']['odom_args'] += (
        ' --Odom/ResetCountdown=7 --Odom/FillInfoData=true --Odom/ImageBufferSize 9')
    pinned = tmp_path / 'localization.yaml'
    pinned.write_text(yaml.safe_dump(source))
    before = pinned.read_bytes()
    original = deepcopy(source)
    requests = load_requests(camera_vo_container(
        source, camera_auto_reset=camera_auto_reset))
    assert [(request.package_name, request.plugin_name, request.node_namespace,
             request.node_name) for request in requests] == [
        ('realsense2_camera', 'realsense2_camera::RealSenseNodeFactory', '/camera', 'camera'),
        ('rtabmap_odom', 'rtabmap_odom::RGBDOdometry', '/vo', 'rgbd_odometry'),
        ('rover_camera', 'rover_camera::CompressedPreview', '/camera', 'camera_preview'),
    ]
    camera, vo, preview = (values(request.parameters) for request in requests)
    assert preview == {
        'image_topic': source['profile']['rgb_topic'],
        'compressed_topic': source['profile']['rgb_topic'] + '/compressed',
    }
    assert camera['enable_sync'] is True and camera['align_depth.enable'] is True
    assert camera['enable_infra1'] is False and camera['enable_infra2'] is False
    assert camera['rgb_camera.color_profile'] == '1280x720x15'
    assert camera['depth_module.depth_profile'] == '848x480x15'
    assert vo['publish_tf'] is False and vo['keep_color'] is True
    assert vo['always_process_most_recent_frame'] is True
    assert vo['topic_queue_size'] == 2 and vo['sync_queue_size'] == 5
    assert vo['qos'] == 1 and vo['qos_imu'] == 2
    assert vo['Odom/ImageDecimation'] == '2'
    assert vo['Odom/ImageBufferSize'] == '1'
    assert vo['Odom/ResetCountdown'] == expected_countdown
    assert vo['Odom/FillInfoData'] == 'false'
    assert 'GFTT/MinDistance' not in vo
    assert set(requests[1].remap_rules) == {
        'rgb/image:=' + source['profile']['rgb_topic'],
        'depth/image:=' + source['profile']['depth_topic'],
        'rgb/camera_info:=' + source['profile']['camera_info_topic'],
        'imu:=' + source['rtabmap']['imu_topic'], 'odom:=/vo/odom',
    }
    assert all(values(request.extra_arguments)['use_intra_process_comms'] is True
               for request in requests)
    assert source == original and pinned.read_bytes() == before


def test_camera_only_composition_owns_odometry_and_preserves_tracking_failure():
    requests = load_requests(camera_vo_container(runtime(), fused=False, camera_auto_reset=False))
    vo = requests[1]
    assert vo.node_namespace == '/rtabmap'
    assert 'odom:=/odom' in vo.remap_rules
    parameters = values(vo.parameters)
    assert parameters['publish_tf'] is True
    assert parameters['Odom/ResetCountdown'] == '0'
    assert values(vo.extra_arguments)['use_intra_process_comms']


def test_process_policy_remains_camera_only_when_not_fused():
    source = runtime()
    source['rtabmap']['odom_args'] += ' --Odom/ResetCountdown 7'
    spec = odometry_spec(source['profile'], source['rtabmap'])
    assert spec['namespace'] == 'rtabmap'
    assert spec['parameters']['publish_tf'] is True
    assert spec['parameters']['keep_color'] is True
    assert ('odom', '/odom') in spec['remappings']
    assert spec['arguments'][-2:] == ['--Odom/FillInfoData', 'false']
    parameters = parameter_layers([odometry_component_parameters(spec)])
    assert parameters['Odom/ResetCountdown'] == '7'
    spec = odometry_spec(source['profile'], source['rtabmap'], camera_auto_reset=False)
    assert spec['arguments'].count('--Odom/ResetCountdown') == 1
    assert parameter_layers([odometry_component_parameters(spec)])['Odom/ResetCountdown'] == '0'


def test_composition_keeps_optional_imu_filter_without_owning_mount_tf():
    source = runtime()
    actions = camera_vo_container(source)
    assert len(actions) == 2 and isinstance(actions[1], Node)
    assert actions[1].node_executable == 'imu_filter_madgwick_node'
    source.pop('imu_filter')
    assert len(camera_vo_container(source)) == 1


@pytest.mark.parametrize('arguments', [['--Odom/ImageBufferSize'], ['--udebug']])
def test_invalid_component_arguments_do_not_silently_change_policy(arguments):
    with pytest.raises(ValueError):
        odometry_component_parameters({'parameters': {}, 'arguments': arguments})
