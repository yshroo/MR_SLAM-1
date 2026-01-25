#!/usr/bin/env python3
"""
MR_SLAM ROS 2 - Complete System Launch File

Launches the entire MR_SLAM system on a single machine, including:
- Multiple FAST-LIO instances (one per robot)
- Global Manager (central optimizer)
- Loop Detection (configurable method)
- Costmap Converter

This is primarily for testing/simulation. For real deployment,
launch robots separately on their respective machines.

Usage:
  # Full system with 3 robots
  ros2 launch mr_slam_ros2 system.launch.py num_robots:=3

  # With RING++ loop detection
  ros2 launch mr_slam_ros2 system.launch.py num_robots:=2 loop_method:=ring_plusplus

  # Simulation mode
  ros2 launch mr_slam_ros2 system.launch.py num_robots:=3 use_sim_time:=true
"""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    GroupAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Package share directory
    mr_slam_share = FindPackageShare('mr_slam_ros2')

    # ====================
    # Launch Arguments
    # ====================
    num_robots_arg = DeclareLaunchArgument(
        'num_robots',
        default_value='3',
        description='Number of robots'
    )

    lidar_type_arg = DeclareLaunchArgument(
        'lidar_type',
        default_value='velodyne',
        description='LiDAR type: velodyne, ouster, livox'
    )

    loop_method_arg = DeclareLaunchArgument(
        'loop_method',
        default_value='ring',
        description='Loop detection method: ring, ring_plusplus, scan_context, disco, none'
    )

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation time'
    )

    enable_costmap_arg = DeclareLaunchArgument(
        'enable_costmap',
        default_value='true',
        description='Enable costmap conversion'
    )

    # ====================
    # Include Launch Files
    # ====================

    # Multi-robot FAST-LIO instances
    multi_robot_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([mr_slam_share, 'launch', 'multi_robot.launch.py'])
        ),
        launch_arguments={
            'num_robots': LaunchConfiguration('num_robots'),
            'lidar_type': LaunchConfiguration('lidar_type'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }.items()
    )

    # Central system (global manager, loop detection, costmap)
    bringup_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([mr_slam_share, 'launch', 'bringup.launch.py'])
        ),
        launch_arguments={
            'num_robots': LaunchConfiguration('num_robots'),
            'loop_method': LaunchConfiguration('loop_method'),
            'enable_costmap': LaunchConfiguration('enable_costmap'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }.items()
    )

    return LaunchDescription([
        # Arguments
        num_robots_arg,
        lidar_type_arg,
        loop_method_arg,
        use_sim_time_arg,
        enable_costmap_arg,

        # Launches
        multi_robot_launch,
        bringup_launch,
    ])
