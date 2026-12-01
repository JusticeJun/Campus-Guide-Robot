"""One odometry input/transport configuration for mapping and localization."""

import hashlib
import json
import os
import shlex
from pathlib import Path
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch.actions import SetEnvironmentVariable
from launch.substitutions import EnvironmentVariable
from launch_ros.actions import Node


def runtime_environment():
    """Defaults for the on-Jetson stack; explicit caller environment wins."""
    config = Path(get_package_share_directory('rover_navigation')) / 'config/cyclonedds.xml'
    defaults = {
        'RMW_IMPLEMENTATION': 'rmw_cyclonedds_cpp',
        'CYCLONEDDS_URI': config.as_uri(),
        'ROS_LOCALHOST_ONLY': '1',
        'OPENCV_FOR_THREADS_NUM': '2',
        'OMP_NUM_THREADS': '2',
        'OPENBLAS_NUM_THREADS': '1',
    }
    return [
        SetEnvironmentVariable(name, EnvironmentVariable(name, default_value=value))
        for name, value in defaults.items()
    ]


def localization_arguments():
    """
    Avoid generating a disposable occupancy grid for each localization query.

    ROS defaults grid creation on even when the map is fixed. Nav2 uses the
    saved map and its independent live obstacle inputs; registration still
    receives the original RGB-D and laser scan. Mapping retains grid creation.
    """
    return ' --RGBD/CreateOccupancyGrid false'


def installed_core_headers_digest():
    """Detect a distribution upgrade before mixing different native ABIs."""
    root = Path('/opt/ros/humble/include/rtabmap-0.23/rtabmap')
    digest = hashlib.sha256()
    for header in sorted(root.rglob('*.h')):
        digest.update(header.relative_to(root).as_posix().encode() + b'\0')
        digest.update(header.read_bytes())
    return digest.hexdigest()


def localization_map_environment(prefix=None):
    """
    Select the verified fixed-map core for the localization process only.

    The odometry processes keep the distribution libraries. A partial startup
    map requires this correction; silently using the unpatched core would again
    hide loaded references after the first match.
    """
    prefix = Path(prefix or os.environ.get('CAMPUS_RTABMAP_NATIVE_PREFIX') or
                  Path(get_package_prefix('rover_navigation')).parent / 'rtabmap_native')
    patch = (Path(get_package_share_directory('rover_navigation')) /
             'native/rtabmap/fixed-map-poses.patch')
    try:
        manifest = json.loads((prefix / 'nativefix.json').read_text())
        library = prefix / 'lib/librtabmap_core.so.0.23.13'
        valid = (
            manifest['schema'] == 1 and manifest['version'] == '0.23.13' and
            manifest['source_commit'] == '25d2135b266761cfd2c0c1e772775a470802e4b0' and
            manifest['public_headers_sha256'] == installed_core_headers_digest() and
            manifest['library'] == 'lib/librtabmap_core.so.0.23.13' and
            manifest['patch_sha256'] == hashlib.sha256(patch.read_bytes()).hexdigest() and
            manifest['library_sha256'] == hashlib.sha256(library.read_bytes()).hexdigest()
        )
        if not valid:
            raise ValueError('native library or patch fingerprint differs')
    except (OSError, KeyError, TypeError, ValueError) as exc:
        raise ValueError(
            'Fixed-map RTAB core is missing or outdated. Rebuild with '
            'rover_navigation/native/rtabmap/build.sh before preparing localization: '
            + str(exc)
        ) from exc
    return [SetEnvironmentVariable('LD_LIBRARY_PATH', [
        str(library.parent.resolve()) + os.pathsep,
        EnvironmentVariable('LD_LIBRARY_PATH', default_value=''),
    ])]


def odometry_spec(profile, rtab_config, fused=False, *, camera_auto_reset=True):
    """Describe one VO policy for either a process or a composable node."""
    def boolean(name, default):
        setting = str(rtab_config.get(name, default)).lower()
        if setting not in ('true', 'false'):
            raise ValueError(f'rtabmap.{name} must be true or false')
        return setting == 'true'

    qos = int(rtab_config.get('qos', 2))
    odom_parameters = {
        'frame_id': 'base_link',
        'odom_frame_id': 'odom',
        'publish_tf': not fused,
        # Processed RGB-D is also the map/mesh archive; retain its RGB channels.
        'keep_color': True,
        'wait_for_transform': float(rtab_config.get('wait_for_transform', 0.2)),
        'wait_imu_to_init': boolean('wait_imu_to_init', True),
        'always_check_imu_tf': boolean('always_check_imu_tf', True),
        'always_process_most_recent_frame': boolean(
            'odom_always_process_most_recent_frame', True
        ),
        'approx_sync': boolean('approx_sync', True),
        'approx_sync_max_interval': float(rtab_config.get('approx_sync_max_interval', 0.02)),
        'topic_queue_size': int(
            rtab_config.get(
                'odom_topic_queue_size',
                2 if fused else rtab_config.get('topic_queue_size', 10),
            )
        ),
        'sync_queue_size': int(
            rtab_config.get(
                'odom_sync_queue_size', 5 if fused else rtab_config.get('sync_queue_size', 10)
            )
        ),
        'qos': int(rtab_config.get('qos_image', qos)),
        'qos_camera_info': int(rtab_config.get('qos_camera_info', qos)),
        'qos_imu': int(rtab_config.get('qos_imu', qos)),
    }
    odom_arguments = (shlex.split(rtab_config.get('args', ''))
                      + shlex.split(rtab_config.get('odom_args', '')))
    if not camera_auto_reset:
        # Remove pinned overrides so the effective policy is unambiguous.
        cleaned = []
        tokens = iter(odom_arguments)
        for token in tokens:
            if token == '--Odom/ResetCountdown':
                next(tokens, None)
            elif not token.startswith('--Odom/ResetCountdown='):
                cleaned.append(token)
        odom_arguments = cleaned
    return {
        'namespace': 'vo' if fused else 'rtabmap',
        'parameters': odom_parameters,
        'arguments': odom_arguments
        # Reset only when an independent local trajectory can bridge the loss.
        # A camera-only odom reset must not silently authorize dead reckoning.
        + (['--Odom/ImageBufferSize', '1'] if fused else [])
        # Under field load ten failed RGB-D updates took over four seconds.
        # Reacquire after two misses; fusion still rejects reset-derived motion.
        + (['--Odom/ResetCountdown', '2'] if fused and camera_auto_reset else [])
        # Mapping retains the visual tracking reference after prolonged loss.
        # Override pinned arguments without changing the map's stored snapshot.
        + ([] if camera_auto_reset else ['--Odom/ResetCountdown', '0'])
        # Consumers use scalar odom_info_lite diagnostics. Skip building unused
        # feature/map arrays; RGB-D data and registration itself are unchanged.
        + ['--Odom/FillInfoData', 'false'],
        'remappings': [
            ('rgb/image', profile['rgb_topic']),
            ('depth/image', profile['depth_topic']),
            ('rgb/camera_info', profile['camera_info_topic']),
            ('imu', rtab_config.get('imu_topic') or '/navigation/unused/imu'),
            ('odom', '/vo/odom' if fused else '/odom'),
        ],
    }


def odometry_node(profile, rtab_config, fused=False, *, camera_auto_reset=True):
    spec = odometry_spec(profile, rtab_config, fused,
                         camera_auto_reset=camera_auto_reset)
    return Node(
        package='rtabmap_odom', executable='rgbd_odometry', name='rgbd_odometry',
        namespace=spec['namespace'], output='screen',
        parameters=[spec['parameters']], arguments=spec['arguments'],
        remappings=spec['remappings'],
    )
