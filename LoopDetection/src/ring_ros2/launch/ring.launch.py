#!/usr/bin/env python3
"""
RING/RING++/Scan Context Loop Detection ROS 2 Launch File

Usage:
  ros2 launch ring_ros2 ring.launch.py method:=ring
  ros2 launch ring_ros2 ring.launch.py method:=ring_plusplus
  ros2 launch ring_ros2 ring.launch.py method:=scan_context
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    # Common parameters
    common_params = {
        'num_robots': LaunchConfiguration('num_robots'),
        'num_ring': LaunchConfiguration('num_ring'),
        'num_sector': LaunchConfiguration('num_sector'),
        'dist_threshold': LaunchConfiguration('dist_threshold'),
        'icp_fitness_threshold': LaunchConfiguration('icp_fitness_threshold'),
        'icp_max_distance': LaunchConfiguration('icp_max_distance'),
        'use_gpu': LaunchConfiguration('use_gpu'),
        'use_sim_time': LaunchConfiguration('use_sim_time'),
    }

    return LaunchDescription([
        DeclareLaunchArgument(
            'method',
            default_value='ring',
            description='Loop detection method: ring, ring_plusplus, or scan_context'
        ),
        DeclareLaunchArgument(
            'num_robots',
            default_value='3',
            description='Number of robots'
        ),
        DeclareLaunchArgument(
            'num_ring',
            default_value='120',
            description='Number of rings in descriptor'
        ),
        DeclareLaunchArgument(
            'num_sector',
            default_value='120',
            description='Number of sectors in descriptor'
        ),
        DeclareLaunchArgument(
            'dist_threshold',
            default_value='0.50',
            description='Descriptor distance threshold for loop candidates'
        ),
        DeclareLaunchArgument(
            'icp_fitness_threshold',
            default_value='0.13',
            description='ICP fitness score threshold'
        ),
        DeclareLaunchArgument(
            'icp_max_distance',
            default_value='5.0',
            description='Max correspondence distance for ICP'
        ),
        DeclareLaunchArgument(
            'use_gpu',
            default_value='true',
            description='Use GPU if available'
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation time'
        ),

        # RING Node
        Node(
            package='ring_ros2',
            executable='ring_node',
            name='ring_node',
            output='screen',
            condition=IfCondition(
                PythonExpression([
                    "'", LaunchConfiguration('method'), "' == 'ring'"
                ])
            ),
            parameters=[common_params]
        ),

        # RING++ Node
        Node(
            package='ring_ros2',
            executable='ring_plusplus_node',
            name='ring_plusplus_node',
            output='screen',
            condition=IfCondition(
                PythonExpression([
                    "'", LaunchConfiguration('method'), "' == 'ring_plusplus'"
                ])
            ),
            parameters=[common_params]
        ),

        # Scan Context Node
        Node(
            package='ring_ros2',
            executable='scan_context_node',
            name='scan_context_node',
            output='screen',
            condition=IfCondition(
                PythonExpression([
                    "'", LaunchConfiguration('method'), "' == 'scan_context'"
                ])
            ),
            parameters=[common_params]
        ),
    ])
