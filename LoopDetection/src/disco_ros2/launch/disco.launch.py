#!/usr/bin/env python3
"""
DiSCO Loop Detection ROS 2 Launch File
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'num_robots',
            default_value='3',
            description='Number of robots in the system'
        ),
        DeclareLaunchArgument(
            'num_ring',
            default_value='40',
            description='Number of rings in DiSCO descriptor'
        ),
        DeclareLaunchArgument(
            'num_sector',
            default_value='120',
            description='Number of sectors in DiSCO descriptor'
        ),
        DeclareLaunchArgument(
            'num_height',
            default_value='20',
            description='Number of height bins in DiSCO descriptor'
        ),
        DeclareLaunchArgument(
            'icp_fitness_threshold',
            default_value='0.10',
            description='ICP fitness score threshold for loop acceptance'
        ),
        DeclareLaunchArgument(
            'icp_max_distance',
            default_value='5.0',
            description='Maximum correspondence distance for ICP'
        ),
        DeclareLaunchArgument(
            'model_path',
            default_value='',
            description='Path to trained DiSCO model checkpoint'
        ),
        DeclareLaunchArgument(
            'use_gpu',
            default_value='true',
            description='Use GPU for inference if available'
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation time'
        ),

        Node(
            package='disco_ros2',
            executable='disco_node',
            name='disco_node',
            output='screen',
            parameters=[{
                'num_robots': LaunchConfiguration('num_robots'),
                'num_ring': LaunchConfiguration('num_ring'),
                'num_sector': LaunchConfiguration('num_sector'),
                'num_height': LaunchConfiguration('num_height'),
                'icp_fitness_threshold': LaunchConfiguration('icp_fitness_threshold'),
                'icp_max_distance': LaunchConfiguration('icp_max_distance'),
                'model_path': LaunchConfiguration('model_path'),
                'use_gpu': LaunchConfiguration('use_gpu'),
                'use_sim_time': LaunchConfiguration('use_sim_time'),
            }]
        ),
    ])
