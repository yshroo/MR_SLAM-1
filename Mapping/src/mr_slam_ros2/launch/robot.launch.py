#!/usr/bin/env python3
"""
MR_SLAM ROS 2 - Single Robot Launch File

Launches FAST-LIO for a single robot with configurable namespace and topics.

Usage:
  ros2 launch mr_slam_ros2 robot.launch.py robot_id:=1
  ros2 launch mr_slam_ros2 robot.launch.py robot_id:=2 lidar_type:=ouster
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Package share directories
    fast_lio_share = FindPackageShare('fast_lio_ros2')

    # Declare launch arguments
    robot_id_arg = DeclareLaunchArgument(
        'robot_id',
        default_value='1',
        description='Robot ID (used for namespace)'
    )

    lidar_type_arg = DeclareLaunchArgument(
        'lidar_type',
        default_value='velodyne',
        description='LiDAR type: velodyne, ouster, livox, etc.'
    )

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation time'
    )

    # Topic remapping arguments
    pointcloud_topic_arg = DeclareLaunchArgument(
        'pointcloud_topic',
        default_value='',
        description='Override pointcloud topic (default: /robot_N/velodyne_points)'
    )

    imu_topic_arg = DeclareLaunchArgument(
        'imu_topic',
        default_value='',
        description='Override IMU topic (default: /robot_N/imu/data)'
    )

    # Build namespace from robot_id
    robot_namespace = PythonExpression(["'robot_' + str(", LaunchConfiguration('robot_id'), ")"])

    # Build default topics from robot_id
    default_pointcloud = PythonExpression([
        "'/robot_' + str(", LaunchConfiguration('robot_id'), ") + '/velodyne_points'"
    ])
    default_imu = PythonExpression([
        "'/robot_' + str(", LaunchConfiguration('robot_id'), ") + '/imu/data'"
    ])

    # Use override topic if provided, otherwise use default
    pointcloud_remap = PythonExpression([
        "('pointcloud', '", LaunchConfiguration('pointcloud_topic'), "') if '",
        LaunchConfiguration('pointcloud_topic'), "' else ('pointcloud', ",
        default_pointcloud, ")"
    ])
    imu_remap = PythonExpression([
        "('imu', '", LaunchConfiguration('imu_topic'), "') if '",
        LaunchConfiguration('imu_topic'), "' else ('imu', ",
        default_imu, ")"
    ])

    # FAST-LIO node
    fast_lio_node = Node(
        package='fast_lio_ros2',
        executable='fastlio_mapping_ros2',
        name='fast_lio',
        namespace=robot_namespace,
        output='screen',
        parameters=[
            PathJoinSubstitution([
                fast_lio_share, 'config',
                PythonExpression(["'", LaunchConfiguration('lidar_type'), "_ros2.yaml'"])
            ]),
            {
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'robot_namespace': robot_namespace,
            },
        ],
        remappings=[
            ('pointcloud', default_pointcloud),
            ('imu', default_imu),
        ]
    )

    # LIO Publisher node (keyframe extraction)
    lio_publisher_node = Node(
        package='fast_lio_ros2',
        executable='lio_publisher_ros2',
        name='lio_publisher',
        namespace=robot_namespace,
        output='screen',
        parameters=[
            {
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'namespace': robot_namespace,
                'dis_th': 1.0,
                'sensor_name': 'velodyne',
                'voxel_size': 0.2,
            },
        ],
    )

    # Elevation Mapping node
    elevation_mapping_node = Node(
        package='elevation_mapping_ros2',
        executable='elevation_mapping_node',
        name='elevation_mapping',
        namespace=robot_namespace,
        output='screen',
        parameters=[
            {
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'robot_name': robot_namespace,
                'robot_id': LaunchConfiguration('robot_id'),
            },
        ],
    )

    return LaunchDescription([
        robot_id_arg,
        lidar_type_arg,
        use_sim_time_arg,
        pointcloud_topic_arg,
        imu_topic_arg,
        fast_lio_node,
        lio_publisher_node,
        elevation_mapping_node,
    ])
