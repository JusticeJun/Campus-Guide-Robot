"""Apply the field navigation defaults to old and current map profiles."""
from .lidar_navigation import configure_navigation_planning
from .speed_policy import apply_speed_policy


def configure_navigation(params, *, turn_speed_m_s, lidar_obstacles,
                         needs_route, fused, externalnav):
    # Also cover per-map YAML that omits these and would inherit Humble's
    # 10 ms tick / 20 ms action acknowledgement deadline under camera load.
    bt_params = params['bt_navigator']['ros__parameters']
    bt_params.setdefault('bt_loop_duration', 50)
    bt_params.setdefault('default_server_timeout', 1000)
    turn_speed = apply_speed_policy(params, turn_speed_m_s)
    configure_navigation_planning(
        params, lidar_obstacles=lidar_obstacles, needs_route=needs_route)
    # Selected only by campus observation missions; existing RViz/default
    # FollowPath goal checker and its tolerances are unchanged.
    goal_params = params['controller_server']['ros__parameters']
    goal_plugins = goal_params.setdefault('goal_checker_plugins', ['goal_checker'])
    if 'observation_goal_checker' not in goal_plugins:
        goal_plugins.append('observation_goal_checker')
    goal_params['observation_goal_checker'] = {
        'plugin': 'nav2_controller::SimpleGoalChecker',
        'stateful': True, 'xy_goal_tolerance': 0.45, 'yaw_goal_tolerance': 0.25,
    }
    # Apply to old per-map YAML too. Validation exercises the same guard as drive.
    params.setdefault('localization_guard', {}).setdefault('ros__parameters', {}).update(
        {'strict_tracking_safety': True, 'tracking_max_age_s': 2.5,
         'integrated_pose': fused,
         'covariance_grace_s': 1.0 if fused else 0.0,
         'tracking_loss_grace_s': 3.0 if fused else 2.0}
    )
    if externalnav:
        # Match the bounded ExternalNav input-gap budget. The bridge still
        # enforces its configured cutoff and FCU health independently.
        params['localization_guard']['ros__parameters']['odometry_timeout_s'] = 2.0
    return turn_speed
