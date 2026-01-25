#!/usr/bin/env python3
"""
MR_SLAM ROS 2 - Full System Bringup Launch File

Launches the complete multi-robot SLAM system including:
- Global Manager (central pose graph optimizer)
- Loop Detection (configurable: ring, ring_plusplus, scan_context, disco)
- Costmap Converter (optional)

Note: Individual robots should be launched separately using robot.launch.py
      to allow flexible deployment across machines.

Usage:
  # Full system with RING loop detection
  ros2 launch mr_slam_ros2 bringup.launch.py num_robots:=3 loop_method:=ring

  # Full system with DiSCO loop detection
  ros2 launch mr_slam_ros2 bringup.launch.py num_robots:=2 loop_method:=disco

  # Without costmap conversion
  ros2 launch mr_slam_ros2 bringup.launch.py enable_costmap:=false
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Package share directories
    mr_slam_share = FindPackageShare('mr_slam_ros2')
    global_manager_share = FindPackageShare('global_manager_ros2')
    ring_ros2_share = FindPackageShare('ring_ros2')
    disco_ros2_share = FindPackageShare('disco_ros2')
    costmap_share = FindPackageShare('costmap_converter_ros2')

    # ====================
    # Launch Arguments
    # ====================

    # System configuration
    num_robots_arg = DeclareLaunchArgument(
        'num_robots',
        default_value='3',
        description='Number of robots in the system'
    )

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation time'
    )

    # Loop detection configuration
    loop_method_arg = DeclareLaunchArgument(
        'loop_method',
        default_value='ring',
        description='Loop detection method: ring, ring_plusplus, scan_context, disco, none'
    )

    enable_loop_detection_arg = DeclareLaunchArgument(
        'enable_loop_detection',
        default_value='true',
        description='Enable loop detection'
    )

    # Costmap configuration
    enable_costmap_arg = DeclareLaunchArgument(
        'enable_costmap',
        default_value='true',
        description='Enable costmap conversion'
    )

    # Global manager configuration
    global_map_frame_arg = DeclareLaunchArgument(
        'global_map_frame',
        default_value='map',
        description='Global map frame ID'
    )

    loop_closure_enable_arg = DeclareLaunchArgument(
        'loop_closure_enable',
        default_value='true',
        description='Enable loop closure in global manager'
    )

    # ====================
    # Global Manager Node
    # ====================
    global_manager_node = Node(
        package='global_manager_ros2',
        executable='global_manager_node_ros2',
        name='global_manager',
        output='screen',
        parameters=[{
            'global_map_frame': LaunchConfiguration('global_map_frame'),
            'loop_closure_enable': LaunchConfiguration('loop_closure_enable'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'discovery_rate': 1.0,
            'composing_rate': 0.5,
            'tf_publish_rate': 10.0,
            'publish_tf': True,
            'submap_voxel_leaf_size': 0.4,
        }]
    )

    # ====================
    # Loop Detection Nodes
    # ====================

    # RING-based loop detection (ring, ring_plusplus, scan_context)
    ring_condition = PythonExpression([
        "'", LaunchConfiguration('loop_method'), "' in ['ring', 'ring_plusplus', 'scan_context'] and ",
        "'", LaunchConfiguration('enable_loop_detection'), "' == 'true'"
    ])

    ring_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([ring_ros2_share, 'launch', 'ring.launch.py'])
        ),
        condition=IfCondition(ring_condition),
        launch_arguments={
            'method': LaunchConfiguration('loop_method'),
            'num_robots': LaunchConfiguration('num_robots'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }.items()
    )

    # DiSCO loop detection
    disco_condition = PythonExpression([
        "'", LaunchConfiguration('loop_method'), "' == 'disco' and ",
        "'", LaunchConfiguration('enable_loop_detection'), "' == 'true'"
    ])

    disco_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([disco_ros2_share, 'launch', 'disco.launch.py'])
        ),
        condition=IfCondition(disco_condition),
        launch_arguments={
            'num_robots': LaunchConfiguration('num_robots'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }.items()
    )

    # ====================
    # Costmap Converter Node
    # ====================
    costmap_condition = PythonExpression([
        "'", LaunchConfiguration('enable_costmap'), "' == 'true'"
    ])

    costmap_node = Node(
        package='costmap_converter_ros2',
        executable='costmap_converter_node',
        name='costmap_converter',
        output='screen',
        condition=IfCondition(costmap_condition),
        parameters=[{
            'source_topic': '/global_map',
            'frame_id': LaunchConfiguration('global_map_frame'),
            'resolution': 0.1,
            'width': 100.0,
            'height': 100.0,
            'origin_x': -50.0,
            'origin_y': -50.0,
            'z_min': -0.5,
            'z_max': 2.0,
            'publish_rate': 1.0,
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }]
    )

    return LaunchDescription([
        # Arguments
        num_robots_arg,
        use_sim_time_arg,
        loop_method_arg,
        enable_loop_detection_arg,
        enable_costmap_arg,
        global_map_frame_arg,
        loop_closure_enable_arg,

        # Nodes
        global_manager_node,
        ring_launch,
        disco_launch,
        costmap_node,
    ])
