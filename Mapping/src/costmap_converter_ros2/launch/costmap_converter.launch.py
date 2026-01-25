#!/usr/bin/env python3
"""
Costmap Converter ROS 2 Launch File
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'source_topic',
            default_value='/global_map',
            description='Input point cloud topic'
        ),
        DeclareLaunchArgument(
            'frame_id',
            default_value='map',
            description='Frame ID for the output costmap'
        ),
        DeclareLaunchArgument(
            'resolution',
            default_value='0.1',
            description='Costmap resolution in meters'
        ),
        DeclareLaunchArgument(
            'width',
            default_value='100.0',
            description='Costmap width in meters'
        ),
        DeclareLaunchArgument(
            'height',
            default_value='100.0',
            description='Costmap height in meters'
        ),
        DeclareLaunchArgument(
            'origin_x',
            default_value='-50.0',
            description='Costmap origin X coordinate'
        ),
        DeclareLaunchArgument(
            'origin_y',
            default_value='-50.0',
            description='Costmap origin Y coordinate'
        ),
        DeclareLaunchArgument(
            'z_min',
            default_value='-0.5',
            description='Minimum height for obstacle detection'
        ),
        DeclareLaunchArgument(
            'z_max',
            default_value='2.0',
            description='Maximum height for obstacle detection'
        ),
        DeclareLaunchArgument(
            'publish_rate',
            default_value='1.0',
            description='Costmap publish rate (Hz)'
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation time'
        ),

        Node(
            package='costmap_converter_ros2',
            executable='costmap_converter_node',
            name='costmap_converter',
            output='screen',
            parameters=[{
                'source_topic': LaunchConfiguration('source_topic'),
                'frame_id': LaunchConfiguration('frame_id'),
                'resolution': LaunchConfiguration('resolution'),
                'width': LaunchConfiguration('width'),
                'height': LaunchConfiguration('height'),
                'origin_x': LaunchConfiguration('origin_x'),
                'origin_y': LaunchConfiguration('origin_y'),
                'z_min': LaunchConfiguration('z_min'),
                'z_max': LaunchConfiguration('z_max'),
                'publish_rate': LaunchConfiguration('publish_rate'),
                'use_sim_time': LaunchConfiguration('use_sim_time'),
            }]
        ),
    ])
