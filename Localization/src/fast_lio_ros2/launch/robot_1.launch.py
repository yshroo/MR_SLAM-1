#!/usr/bin/env python3
"""
FAST-LIO ROS 2 Launch File for Robot 1
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import os


def generate_launch_description():
    # Get the package share directory
    pkg_share = FindPackageShare('fast_lio_ros2')

    # Declare launch arguments
    config_file_arg = DeclareLaunchArgument(
        'config_file',
        default_value=PathJoinSubstitution([pkg_share, 'config', 'velodyne.yaml']),
        description='Path to the config file'
    )

    namespace_arg = DeclareLaunchArgument(
        'namespace',
        default_value='robot_1',
        description='Namespace for the robot'
    )

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation time'
    )

    # FAST-LIO node
    fast_lio_node = Node(
        package='fast_lio_ros2',
        executable='fastlio_mapping_ros2',
        name='fast_lio',
        namespace=LaunchConfiguration('namespace'),
        output='screen',
        parameters=[
            LaunchConfiguration('config_file'),
            {'use_sim_time': LaunchConfiguration('use_sim_time')},
            {'robot_namespace': LaunchConfiguration('namespace')},
        ],
        remappings=[
            ('pointcloud', '/robot_1/velodyne_points'),
            ('imu', '/robot_1/imu/data'),
        ]
    )

    return LaunchDescription([
        config_file_arg,
        namespace_arg,
        use_sim_time_arg,
        fast_lio_node,
    ])
