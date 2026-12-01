"""Validate localization evidence and classify failures that affect active goals."""
import math

RECEIPT_GAPS = frozenset({'stale_odom_info', 'stale_odom_localization'})

TRACKING_FAILURES = RECEIPT_GAPS | {
    'external_navigation_not_ready',
    'invalid_odom_pose_or_covariance',
    'invalid_odometry_twist',
    'invalid_tf_map_base_link',
    'invalid_tf_map_odom',
    'invalid_tf_odom_base_link',
    'invalid_tf_transform',
    'missing_tf',
    'stale_tf_map_odom',
    'stale_tf_odom_base_link',
    'stale_tracking_stamp',
    'visual_odometry_lost',
    'waiting_odom_info',
    'waiting_odom_localization',
}

RECOVERABLE = TRACKING_FAILURES | {
    'coarse_hint_verified_ready_false',
    'delayed_tf_odom_base_link',
    'invalid_map_pose_or_covariance',
    'missing_coarse_hint_verified_ready',
    'stale_coarse_hint_verified_ready',
    'stopped_invalid_controller_command',
    'stopped_stale_controller_command',
    'stopped_stale_controller_path',
    'waiting_for_fcu_feedback',
    'waiting_native_localization',
}


def recoverable(reason):
    return reason in RECOVERABLE or reason.startswith((
        'stale_lifecycle_', 'waiting_active_', 'waiting_native_localization_after_',
    ))


def valid_estimate(msg, frame, position_variance, yaw_variance):
    pose = msg.pose.pose
    values = [
        pose.position.x,
        pose.position.y,
        pose.position.z,
        pose.orientation.x,
        pose.orientation.y,
        pose.orientation.z,
        pose.orientation.w,
        *msg.pose.covariance,
    ]
    norm = sum(x * x for x in values[3:7])
    return (
        msg.header.frame_id == frame
        and all(math.isfinite(x) for x in values)
        and abs(norm - 1.0) < 0.01
        and all(0 < msg.pose.covariance[i] <= position_variance for i in (0, 7))
        and 0 < msg.pose.covariance[35] <= yaw_variance
    )


def valid_transform(msg):
    translation, rotation = msg.transform.translation, msg.transform.rotation
    values = [
        translation.x,
        translation.y,
        translation.z,
        rotation.x,
        rotation.y,
        rotation.z,
        rotation.w,
    ]
    return (
        all(math.isfinite(x) for x in values) and abs(sum(x * x for x in values[3:]) - 1.0) < 0.01
    )
