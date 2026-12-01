"""One location gate for planning, preparation and presentation."""
import math
import time


def finite_pose(pose):
    return (isinstance(pose, dict) and all(isinstance(pose.get(k), (int, float))
            and not isinstance(pose[k], bool) and math.isfinite(pose[k]) for k in ('x', 'y', 'yaw')))


def telemetry_fresh(state, now=None):
    stamp = state.get('status_monotonic')
    if not state.get('connected'):
        return False
    if stamp is None:
        return True  # Older diagnostic bridges do not publish a heartbeat time.
    return (type(stamp) in (float, int) and math.isfinite(stamp)
            and -.1 <= (time.monotonic() if now is None else now)-stamp <= 3.)


def position_known(state, now=None):
    """A current position is independent of arming and navigation lifecycle."""
    if not telemetry_fresh(state, now) or not state.get('map_match') or not finite_pose(state.get('pose')):
        return False
    # Live workers provide explicit localization evidence. Older/test bridges
    # lack this field and retain their conservative readiness gate.
    if 'pose_valid' in state:
        return state['pose_valid'] is True
    ext = state.get('external_navigation') or {}
    return bool(state.get('ready') and not ext.get('fault_latched')
                and not state.get('reason', '').startswith('stop_latched:'))


def display_state(state, now=None):
    """Never serialize an old TF as the vehicle's current position."""
    if not telemetry_fresh(state, now):
        reason = ('차량 상태 수신이 지연되고 있습니다.' if state.get('connected')
                  else state.get('reason') or '차량 상태 수신을 기다리고 있습니다.')
        return {'connected':False, 'telemetry_fresh':False, 'ready':False, 'map_match':False,
                'reason':reason, 'pose_reason':reason, 'pose_valid':False, 'pose':None,
                'path':[], 'path_goal_id':None, 'tracking_path':[], 'tracking_path_goal_id':None,
                'fcu':None, 'stationary':None, 'camera_age':None, 'navigation':'unknown',
                'external_goal':None, 'external_navigation':{'fresh':False}}
    result = {**state, 'telemetry_fresh':True}
    known = position_known(state, now)
    result['pose_valid'] = known
    if not known:
        result.update(pose=None, path=[], path_goal_id=None,
                      tracking_path=[], tracking_path_goal_id=None)
        result.setdefault('pose_reason', '현재 위치를 확인할 수 없습니다.')
    return result


def localization_pose_reason(pose, *, pose_age, odom_age, odom_received_age,
                             localization, localization_age, localization_stamp_age):
    """Validate live tracking evidence, without requiring a match at every frame."""
    if not finite_pose(pose):
        return 'invalid_pose'
    for age, limit, reason in ((pose_age, 1., 'stale_pose'),
                              (odom_age, 1., 'stale_odometry'),
                              (odom_received_age, 1., 'stale_odometry'),
                              (localization_age, 2., 'stale_localization_state'),
                              (localization_stamp_age, 2., 'stale_localization_state')):
        if age is None or not math.isfinite(age) or not -.2 <= age <= limit:
            return reason
    if not localization.get('session_id') or localization.get('position_valid') is not True:
        return localization.get('position_reason') or 'waiting_verified_localization'
    return ''


def location_ready(state):
    ext = state.get('external_navigation') or {}
    return bool(position_known(state) and state.get('ready')
                and not ext.get('fault_latched')
                and not state.get('reason', '').startswith('stop_latched:'))
