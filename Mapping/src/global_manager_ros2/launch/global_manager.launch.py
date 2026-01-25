#!/usr/bin/env python3
"""
Global Manager ROS 2 Launch File
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'global_map_frame',
            default_value='map',
            description='Global map frame ID'
        ),
        DeclareLaunchArgument(
            'discovery_rate',
            default_value='1.0',
            description='Robot discovery rate (Hz)'
        ),
        DeclareLaunchArgument(
            'composing_rate',
            default_value='0.5',
            description='Map composing rate (Hz)'
        ),
        DeclareLaunchArgument(
            'tf_publish_rate',
            default_value='10.0',
            description='TF publish rate (Hz)'
        ),
        DeclareLaunchArgument(
            'publish_tf',
            default_value='true',
            description='Whether to publish TF'
        ),
        DeclareLaunchArgument(
            'loop_closure_enable',
            default_value='true',
            description='Enable loop closure'
        ),
        DeclareLaunchArgument(
            'submap_voxel_leaf_size',
            default_value='0.4',
            description='Voxel filter leaf size'
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation time'
        ),

        Node(
            package='global_manager_ros2',
            executable='global_manager_node_ros2',
            name='global_manager',
            output='screen',
            parameters=[{
                'global_map_frame': LaunchConfiguration('global_map_frame'),
                'discovery_rate': LaunchConfiguration('discovery_rate'),
                'composing_rate': LaunchConfiguration('composing_rate'),
                'tf_publish_rate': LaunchConfiguration('tf_publish_rate'),
                'publish_tf': LaunchConfiguration('publish_tf'),
                'loop_closure_enable': LaunchConfiguration('loop_closure_enable'),
                'submap_voxel_leaf_size': LaunchConfiguration('submap_voxel_leaf_size'),
                'use_sim_time': LaunchConfiguration('use_sim_time'),
            }]
        ),
    ])
