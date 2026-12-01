"""Build the optional field recording actions for a navigation session."""
import sys

from launch.actions import ExecuteProcess, LogInfo, RegisterEventHandler
from launch.event_handlers import OnProcessExit


def recording_actions(session, profile, runtime, record_camera):
    topics = [
        '/rosout',
        '/map',
        '/navigation/route_map',
        '/gps_navigation/route',
        '/plan',
        '/global_costmap/costmap',
        '/local_costmap/costmap',
        '/local_plan',
        '/odom',
        '/rtabmap/odom_info_lite',
        '/diagnostics',
        '/rtabmap/localization_pose',
        '/rtabmap/info',
        '/tf',
        '/tf_static',
        '/navigation/status',
        '/navigation/route_status',
        '/navigation/ready',
        '/navigation/route_active',
        '/cmd_vel',
        '/cmd_vel_guarded',
        '/mavros/setpoint_raw/local',
        '/mavros/state',
        '/mavros/global_position/global',
        '/mavros/global_position/compass_hdg',
        '/mavros/imu/data',
        '/cmd_vel_nav',
        '/parameter_events',
        '/lookahead_point',
        '/received_global_plan',
        '/speed_limit',
        # Record candidate measured motion and its estimator health so a VO
        # loss can be distinguished from commanded motion. These topics are
        # diagnostic inputs only; they do not become odometry or TF sources.
        '/mavros/local_position/odom',
        '/mavros/local_position/velocity_body',
        '/mavros/local_position/velocity_local',
        '/mavros/estimator_status',
        '/mavros/imu/data_raw',
        '/mavros/rc/out',
        '/navigate_to_pose/_action/status',
        '/navigate_to_pose/_action/feedback',
        '/navigate_through_poses/_action/status',
        '/navigate_through_poses/_action/feedback',
        '/scan_raw',
        '/scan_front',
        '/scan_front_safety',
        '/vo/odom',
        '/vo/odom_info_lite',
        '/lio/odom',
        '/lio/odom_info_lite',
        '/odometry/filtered',
        '/localization/visual_measurement',
        '/localization/lidar_measurement',
        '/localization/lateral_constraint',
        '/localization/fcu_gyro',
        '/localization/odom_info',
        '/localization/fusion_status',
        '/navigation/localization_state',
        '/navigation/stop_latched',
        '/navigation/operator_paused',
        '/navigation/recording_status',
        '/external_navigation/status',
        '/external_navigation/ready',
        '/external_navigation/drive_state',
        '/cmd_vel_vehicle',
        '/global_costmap/costmap_updates',
        '/local_costmap/costmap_updates',
        '/local_costmap/published_footprint',
        '/behavior_tree_log',
    ]
    topics.append(profile['camera_info_topic'])
    imu_topic = runtime['rtabmap'].get('imu_topic')
    if imu_topic and imu_topic not in topics:
        topics.append(imu_topic)
    if record_camera:
        topics.extend(
            profile[key] for key in ('rgb_topic', 'depth_topic')
        )
    recorder = ExecuteProcess(
        prefix='nice -n 10 ionice -c 3',
        output='log',
        cmd=[
            sys.executable, '-m', 'rover_navigation.field_bag',
            '--directory', str(session), '--',
            'ros2',
            'bag',
            'record',
            '--include-hidden-topics',
            '--max-bag-size', str(256 * 1024 * 1024),
            '--max-bag-duration', '60',
            '--max-cache-size', str(16 * 1024 * 1024),
            '--storage-preset-profile', 'resilient',
            '-o',
            str(session / 'bag'),
            *dict.fromkeys(topics),
        ],
    )
    return [
        recorder,
        RegisterEventHandler(
            OnProcessExit(
                target_action=recorder,
                on_exit=[
                    LogInfo(
                        msg=(
                            'Diagnostic recorder exited; see '
                            'bag_status.json. Navigation continues.'
                        )
                    )
                ],
            )
        ),
    ]
