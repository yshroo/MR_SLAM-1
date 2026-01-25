#!/usr/bin/env python3
"""
Elevation Mapping ROS 2 Launch File

Usage:
  ros2 launch elevation_mapping_ros2 elevation_mapping.launch.py
  ros2 launch elevation_mapping_ros2 elevation_mapping.launch.py robot_name:=robot_2
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = FindPackageShare('elevation_mapping_ros2')

    # Declare launch arguments
    robot_name_arg = DeclareLaunchArgument(
        'robot_name',
        default_value='robot_1',
        description='Robot name for namespacing'
    )

    robot_id_arg = DeclareLaunchArgument(
        'robot_id',
        default_value='0',
        description='Robot ID'
    )

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation time'
    )

    config_file_arg = DeclareLaunchArgument(
        'config_file',
        default_value=PathJoinSubstitution([pkg_share, 'config', 'default.yaml']),
        description='Path to configuration file'
    )

    # Elevation mapping node
    elevation_mapping_node = Node(
        package='elevation_mapping_ros2',
        executable='elevation_mapping_node',
        name='elevation_mapping',
        namespace=LaunchConfiguration('robot_name'),
        output='screen',
        parameters=[
            LaunchConfiguration('config_file'),
            {
                'robot_name': LaunchConfiguration('robot_name'),
                'robot_id': LaunchConfiguration('robot_id'),
                'use_sim_time': LaunchConfiguration('use_sim_time'),
            }
        ],
        remappings=[
            ('velodyne_points', 'velodyne_points'),
            ('camera/image_raw', 'camera/image_raw'),
        ]
    )

    return LaunchDescription([
        robot_name_arg,
        robot_id_arg,
        use_sim_time_arg,
        config_file_arg,
        elevation_mapping_node,
    ])
