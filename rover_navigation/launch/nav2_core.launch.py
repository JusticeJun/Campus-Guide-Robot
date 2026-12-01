"""Nav2 processes used by campus navigation; preserve the standard command chain."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    params = ParameterFile(RewrittenYaml(
        source_file=LaunchConfiguration('params_file'), root_key='',
        param_rewrites={'use_sim_time': LaunchConfiguration('use_sim_time')},
        convert_types=True), allow_substs=True)
    components = [
        ('nav2_controller', 'controller_server', [('cmd_vel', 'cmd_vel_nav')]),
        ('nav2_planner', 'planner_server', []),
        ('nav2_behaviors', 'behavior_server', []),
        ('nav2_bt_navigator', 'bt_navigator', []),
        ('nav2_velocity_smoother', 'velocity_smoother',
         [('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel')]),
    ]
    actions = [DeclareLaunchArgument('params_file'),
               DeclareLaunchArgument('use_sim_time', default_value='false'),
               DeclareLaunchArgument('autostart', default_value='true')]
    for package, name, remaps in components:
        actions.append(Node(package=package, executable=name, name=name,
                            output='screen', parameters=[params],
                            remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static'), *remaps]))
    actions.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                        name='lifecycle_manager_navigation', output='screen', parameters=[{
                            'use_sim_time': LaunchConfiguration('use_sim_time'),
                            'autostart': LaunchConfiguration('autostart'),
                            'node_names': [name for _, name, _ in components],
                        }]))
    return LaunchDescription(actions)
