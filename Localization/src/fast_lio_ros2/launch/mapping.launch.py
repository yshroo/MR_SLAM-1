#!/usr/bin/env python3
"""
FAST-LIO ROS 2 Generic Launch File
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def launch_setup(context, *args, **kwargs):
    # Get launch configurations
    namespace = LaunchConfiguration('namespace').perform(context)
    lidar_topic = LaunchConfiguration('lidar_topic').perform(context)
    imu_topic = LaunchConfiguration('imu_topic').perform(context)
    config_file = LaunchConfiguration('config_file').perform(context)
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context)

    # FAST-LIO node
    fast_lio_node = Node(
        package='fast_lio_ros2',
        executable='fastlio_mapping_ros2',
        name='fast_lio',
        namespace=namespace,
        output='screen',
        parameters=[
            config_file,
            {
                'use_sim_time': use_sim_time == 'true',
                'robot_namespace': namespace,
                'common.lid_topic': lidar_topic,
                'common.imu_topic': imu_topic,
            },
        ],
        remappings=[
            ('pointcloud', lidar_topic),
            ('imu', imu_topic),
        ]
    )

    return [fast_lio_node]


def generate_launch_description():
    # Get the package share directory
    pkg_share = FindPackageShare('fast_lio_ros2')

    return LaunchDescription([
        DeclareLaunchArgument(
            'config_file',
            default_value=PathJoinSubstitution([pkg_share, 'config', 'velodyne.yaml']),
            description='Path to the config file'
        ),
        DeclareLaunchArgument(
            'namespace',
            default_value='',
            description='Namespace for the robot'
        ),
        DeclareLaunchArgument(
            'lidar_topic',
            default_value='/velodyne_points',
            description='LiDAR point cloud topic'
        ),
        DeclareLaunchArgument(
            'imu_topic',
            default_value='/imu/data',
            description='IMU data topic'
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation time'
        ),
        OpaqueFunction(function=launch_setup),
    ])
