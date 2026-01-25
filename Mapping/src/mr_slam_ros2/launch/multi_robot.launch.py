#!/usr/bin/env python3
"""
MR_SLAM ROS 2 - Multi-Robot Launch File

Launches FAST-LIO for multiple robots. This is a convenience launch file
for testing on a single machine. For distributed deployment, use robot.launch.py
on each robot's machine.

Usage:
  # Launch 3 robots with Velodyne LiDAR
  ros2 launch mr_slam_ros2 multi_robot.launch.py num_robots:=3

  # Launch 2 robots with Ouster LiDAR
  ros2 launch mr_slam_ros2 multi_robot.launch.py num_robots:=2 lidar_type:=ouster
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, GroupAction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.substitutions import FindPackageShare


def launch_robots(context, *args, **kwargs):
    """Dynamically create robot nodes based on num_robots parameter."""

    num_robots = int(LaunchConfiguration('num_robots').perform(context))
    lidar_type = LaunchConfiguration('lidar_type').perform(context)
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context)

    fast_lio_share = FindPackageShare('fast_lio_ros2')

    robot_nodes = []

    for robot_id in range(1, num_robots + 1):
        namespace = f'robot_{robot_id}'
        pointcloud_topic = f'/{namespace}/velodyne_points'
        imu_topic = f'/{namespace}/imu/data'

        config_file = PathJoinSubstitution([
            fast_lio_share, 'config', f'{lidar_type}.yaml'
        ])

        node = GroupAction([
            PushRosNamespace(namespace),
            Node(
                package='fast_lio_ros2',
                executable='fastlio_mapping_ros2',
                name='fast_lio',
                output='screen',
                parameters=[
                    config_file,
                    {
                        'use_sim_time': use_sim_time == 'true',
                        'robot_namespace': namespace,
                    },
                ],
                remappings=[
                    ('pointcloud', pointcloud_topic),
                    ('imu', imu_topic),
                ]
            ),
        ])

        robot_nodes.append(node)

    return robot_nodes


def generate_launch_description():
    # Declare launch arguments
    num_robots_arg = DeclareLaunchArgument(
        'num_robots',
        default_value='3',
        description='Number of robots to launch'
    )

    lidar_type_arg = DeclareLaunchArgument(
        'lidar_type',
        default_value='velodyne',
        description='LiDAR type: velodyne, ouster, livox'
    )

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation time'
    )

    return LaunchDescription([
        num_robots_arg,
        lidar_type_arg,
        use_sim_time_arg,
        OpaqueFunction(function=launch_robots),
    ])
