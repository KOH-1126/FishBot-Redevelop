"""Broadcast TF from the existing ESP32 /odom publisher."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('odom_topic', default_value='/odom'),
        DeclareLaunchArgument('odom_frame', default_value='odom'),
        DeclareLaunchArgument('base_frame', default_value='base_footprint'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(
            package='fishbot_odometry', executable='odom_tf', output='screen',
            parameters=[{
                'odom_topic': ParameterValue(LaunchConfiguration('odom_topic'), value_type=str),
                'odom_frame': ParameterValue(LaunchConfiguration('odom_frame'), value_type=str),
                'base_frame': ParameterValue(LaunchConfiguration('base_frame'), value_type=str),
                'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
            }],
        ),
    ])
