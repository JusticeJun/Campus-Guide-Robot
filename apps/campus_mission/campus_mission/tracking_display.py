"""Freshness of controller path telemetry; never used to authorize motion."""
from .location_readiness import finite_pose


def tracking_display(sample, *, owner, session, ros_now_ns, now, goal_started_ns=0):
    empty = {'tracking_path': [], 'tracking_path_goal_id': None,
             'tracking_path_age': None}
    if not sample or not owner or not session:
        return empty
    age = (ros_now_ns-sample['stamp_ns'])/1e9
    received_age = now-sample['received_at']
    if (sample['goal_id'] != owner or sample['session_id'] != session
            or sample['stamp_ns'] < goal_started_ns
            or not -.2 <= age <= 1.5 or not 0 <= received_age <= 1.5
            or not sample['path'] or not all(finite_pose(p) for p in sample['path'])):
        return empty
    return {'tracking_path': sample['path'], 'tracking_path_goal_id': owner,
            'tracking_path_age': age}
