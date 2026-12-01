"""Shared sensor fusion and scan wiring for mapping and navigation."""

from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node
from rover_navigation.rtab_runtime import odometry_node


def fused_nodes(profile, config, *, camera_auto_reset=True, include_visual=True,
                forward_travel_weighting=True):
    share = Path(get_package_share_directory('rover_navigation'))
    return [
        *([odometry_node(profile, config, fused=True, camera_auto_reset=camera_auto_reset)]
          if include_visual else []),
        Node(package='rover_navigation', executable='imu_telemetry', name='raw_imu_telemetry',
             parameters=[{'message_id': 27, 'imu_topic': '/mavros/imu/data_raw'}],
             output='screen'),
        Node(package='rtabmap_odom', executable='icp_odometry', namespace='lio',
             name='icp_odometry', output='screen', parameters=[{
                 'frame_id': 'base_link', 'odom_frame_id': 'lidar_odom', 'publish_tf': False,
                 'wait_imu_to_init': False, 'qos': 2, 'topic_queue_size': 1,
                 # Use the A1's full measured range for odometry. The 8 m
                 # obstacle horizon is separate and must not discard landmarks.
                 'scan_range_min': 0.15, 'scan_range_max': 12.0,
                 'wait_for_transform': 0.0,
                 'scan_voxel_size': 0.05, 'always_process_most_recent_frame': True,
                 'Reg/Force3DoF': 'true', 'Icp/PointToPlane': 'true',
                 'Icp/PointToPlaneK': '10', 'Icp/Iterations': '20',
                 'Icp/MaxCorrespondenceDistance': '0.3',
                 # Outdoor scans include many no-return rays. The 2026-11-15
                 # replay retained 50-75 correspondences but the 0.2 ratio
                 # rejected them repeatedly; RTAB's 0.1 default tracks them.
                 # Degeneracy, residual and fusion velocity checks still apply.
                 'Icp/CorrespondenceRatio': '0.1',
                 # Do not count a guess constrained by one wall as independent
                 # measured forward motion when camera tracking is unavailable.
                 'Icp/PointToPlaneLowComplexityStrategy': '0',
                 # Average recent measured motion for ICP's search guess.
                 # A noisy single-scan delta otherwise extrapolated 1.3 m/s
                 # on a 0.5 m/s rover and caused repeated registration resets.
                 # This changes the guess, not correspondence acceptance.
                 'Odom/GuessSmoothingDelay': '0.4',
                 # Reacquire an adjacent scan pair promptly when the old
                 # reference is lost through a turn in navigation.
                 'Odom/ResetCountdown': '2' if camera_auto_reset else '10',
                 'OdomF2M/ScanMaxSize': '2000',
                 # Reuse an overlapping scan as the reference through turns.
                 # Matching surface normals limits sideways sliding along walls.
                 # Degenerate geometry still rejects the scan (strategy 0).
                 **({'Odom/Strategy': '1', 'Odom/ScanKeyFrameThr': '0.90'}
                    if camera_auto_reset else {}),
             }], remappings=[('scan', '/scan_front')]),
        Node(package='robot_localization', executable='ekf_node', name='local_ekf',
             parameters=[str(share / 'config/local_ekf.yaml')], output='screen'),
        Node(package='rover_navigation', executable='fusion_inputs', name='fusion_inputs',
             parameters=[{'forward_travel_weighting': forward_travel_weighting}],
             output='screen'),
    ]


def scan_arguments(config):
    # Camera RGB/depth sync keeps its original 20ms bound in odometry_node.
    # RTAB's processed RGB-D + 5-10Hz scan need a separate, wider bound.
    return {
        'subscribe_scan': 'true', 'scan_topic': '/scan_front', 'qos_scan': '2',
        'approx_sync': 'true', 'approx_sync_max_interval': '0.2',
        'topic_queue_size': '30', 'sync_queue_size': '30',
        'odom_frame_id': 'odom', 'rgbd_topic': '/vo/odom_rgbd_image',
    }


def registration_arguments():
    # Place recognition uses visual geometry; sparse 200-degree scan overlap
    # must not veto an otherwise valid visual loop closure. Keep separate
    # one-to-many proximity ICP (previously auto-enabled by VisIcp), strict ICP
    # correspondence checks, scan storage and combined occupancy mapping.
    return (' --Reg/Strategy 0 --Reg/Force3DoF true'
            ' --RGBD/ProximityBySpace true --RGBD/ProximityPathMaxNeighbors 10'
            ' --Grid/Sensor 2 --Icp/PointToPlane true --Icp/Iterations 20'
            ' --Icp/VoxelSize 0.05 --Icp/MaxCorrespondenceDistance 0.3'
            ' --Icp/CorrespondenceRatio 0.2')
