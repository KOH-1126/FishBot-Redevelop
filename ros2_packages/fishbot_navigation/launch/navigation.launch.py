"""Bring up static-map navigation on an existing FishBot hardware graph."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory('fishbot_navigation'))
    params_file = LaunchConfiguration('params_file')
    autostart = LaunchConfiguration('autostart')
    localization_manager = 'lifecycle_manager_localization'
    navigation_manager = 'lifecycle_manager_navigation'

    def server(package, executable, name=None, *, overrides=None, remappings=None):
        parameters = [params_file]
        if overrides:
            parameters.append(overrides)
        return Node(
            package=package, executable=executable, name=name or executable,
            parameters=parameters, remappings=remappings or [], output='screen',
        )

    def manager(name, nodes):
        return Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name=name, output='screen',
            parameters=[{'autostart': False, 'node_names': nodes}],
        )

    def start_manager(name):
        return ExecuteProcess(
            cmd=['ros2', 'service', 'call', f'/{name}/manage_nodes',
                 'nav2_msgs/srv/ManageLifecycleNodes', '{command: 0}'],
            name=f'start_{name}', output='screen',
        )

    localization = [
        server('nav2_map_server', 'map_server', overrides={
            'yaml_filename': ParameterValue(LaunchConfiguration('map'), value_type=str),
        }),
        server('nav2_amcl', 'amcl'),
    ]
    navigation = [
        # The only path to the firmware is through the smoother, monitor and guard.
        server('nav2_collision_monitor', 'collision_monitor'),
        server('nav2_velocity_smoother', 'velocity_smoother', remappings=[
            ('cmd_vel', 'nav/cmd_vel_raw'), ('cmd_vel_smoothed', 'nav/cmd_vel_smoothed'),
        ]),
        server('nav2_controller', 'controller_server', remappings=[
            ('cmd_vel', 'nav/cmd_vel_raw'),
        ]),
        server('nav2_planner', 'planner_server'),
        server('nav2_behaviors', 'behavior_server', remappings=[
            ('cmd_vel', 'nav/cmd_vel_raw'),
        ]),
        server('nav2_bt_navigator', 'bt_navigator', overrides={
            'default_nav_to_pose_bt_xml': str(share / 'behavior_trees' / 'navigate_to_pose.xml'),
            'default_nav_through_poses_bt_xml':
                str(share / 'behavior_trees' / 'navigate_through_poses.xml'),
        }),
    ]
    return LaunchDescription([
        DeclareLaunchArgument('map', description='Absolute path to a saved occupancy map YAML'),
        DeclareLaunchArgument('params_file', default_value=str(share / 'config' / 'nav2.yaml')),
        DeclareLaunchArgument('autostart', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('cmd_vel_topic', default_value='/cmd_vel',
                              description='Final Twist output to the FishBot firmware'),
        *localization,
        *navigation,
        server('fishbot_navigation', 'nav_velocity_guard', remappings=[
            ('cmd_vel', LaunchConfiguration('cmd_vel_topic')),
        ]),
        manager(localization_manager, ['map_server', 'amcl']),
        manager(navigation_manager, [
            # The global costmap waits for AMCL before the rolling map uses map->odom.
            'collision_monitor', 'velocity_smoother', 'planner_server',
            'controller_server', 'behavior_server', 'bt_navigator',
        ]),
        # Let DDS match lifecycle service clients and servers before sending transitions.
        TimerAction(period=2.0, condition=IfCondition(autostart), actions=[
            start_manager(localization_manager),
            start_manager(navigation_manager),
        ]),
    ])
