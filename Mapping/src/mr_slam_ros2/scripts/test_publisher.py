#!/usr/bin/env python3
"""
MR_SLAM ROS 2 Test Publisher

Publishes synthetic sensor data for testing the MR_SLAM pipeline.
Generates fake LiDAR point clouds and IMU data for multiple robots.

Usage:
  ros2 run mr_slam_ros2 test_publisher.py --ros-args -p num_robots:=2
"""

import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from sensor_msgs.msg import PointCloud2, Imu, PointField
from geometry_msgs.msg import Pose, PoseStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Header
import struct


class TestPublisher(Node):
    """Publishes synthetic sensor data for testing."""

    def __init__(self):
        super().__init__('test_publisher')

        # Parameters
        self.declare_parameter('num_robots', 2)
        self.declare_parameter('publish_rate', 10.0)
        self.declare_parameter('lidar_points', 1000)

        self.num_robots = self.get_parameter('num_robots').value
        self.publish_rate = self.get_parameter('publish_rate').value
        self.lidar_points = self.get_parameter('lidar_points').value

        # Robot state (position, yaw)
        self.robot_states = {}
        for i in range(self.num_robots):
            self.robot_states[i] = {
                'x': float(i * 5),  # Start robots 5m apart
                'y': 0.0,
                'z': 0.0,
                'yaw': 0.0,
                'time': 0.0,
            }

        # Publishers for each robot
        self.pointcloud_pubs = {}
        self.imu_pubs = {}
        self.odom_pubs = {}

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            depth=10
        )

        for i in range(self.num_robots):
            robot_ns = f'/robot_{i+1}'

            self.pointcloud_pubs[i] = self.create_publisher(
                PointCloud2, f'{robot_ns}/velodyne_points', qos
            )
            self.imu_pubs[i] = self.create_publisher(
                Imu, f'{robot_ns}/imu/data', qos
            )
            self.odom_pubs[i] = self.create_publisher(
                Odometry, f'{robot_ns}/odom', qos
            )

            self.get_logger().info(f'Publishing to {robot_ns}')

        # Timer
        self.timer = self.create_timer(1.0 / self.publish_rate, self.timer_callback)
        self.start_time = self.get_clock().now()

        self.get_logger().info(
            f'Test Publisher initialized: {self.num_robots} robots, '
            f'{self.publish_rate} Hz, {self.lidar_points} points/scan'
        )

    def timer_callback(self):
        """Publish synthetic data for all robots."""
        current_time = self.get_clock().now()
        elapsed = (current_time - self.start_time).nanoseconds / 1e9

        for robot_id in range(self.num_robots):
            # Update robot state (circular motion)
            state = self.robot_states[robot_id]
            state['time'] = elapsed

            # Each robot moves in a circle with different phase
            phase = robot_id * math.pi / self.num_robots
            radius = 5.0
            angular_speed = 0.1  # rad/s

            state['x'] = radius * math.cos(angular_speed * elapsed + phase) + robot_id * 10
            state['y'] = radius * math.sin(angular_speed * elapsed + phase)
            state['yaw'] = angular_speed * elapsed + phase + math.pi / 2

            # Publish data
            self.publish_pointcloud(robot_id, current_time)
            self.publish_imu(robot_id, current_time)
            self.publish_odom(robot_id, current_time)

    def publish_pointcloud(self, robot_id: int, stamp):
        """Publish synthetic LiDAR point cloud."""
        state = self.robot_states[robot_id]

        # Generate points in a circular pattern (simulating a room)
        points = []
        for i in range(self.lidar_points):
            angle = 2 * math.pi * i / self.lidar_points
            # Vary distance to simulate walls at different distances
            base_distance = 10.0 + 5.0 * math.sin(4 * angle)
            distance = base_distance + np.random.normal(0, 0.1)

            # Point in sensor frame
            x = distance * math.cos(angle)
            y = distance * math.sin(angle)
            z = np.random.uniform(-0.5, 2.0)

            points.append([x, y, z, 1.0])  # x, y, z, intensity

        # Create PointCloud2 message
        msg = PointCloud2()
        msg.header = Header()
        msg.header.stamp = stamp.to_msg()
        msg.header.frame_id = f'robot_{robot_id+1}/velodyne'

        msg.height = 1
        msg.width = len(points)

        msg.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name='intensity', offset=12, datatype=PointField.FLOAT32, count=1),
        ]
        msg.is_bigendian = False
        msg.point_step = 16
        msg.row_step = msg.point_step * len(points)
        msg.is_dense = True

        # Pack point data
        data = []
        for p in points:
            data.append(struct.pack('ffff', p[0], p[1], p[2], p[3]))
        msg.data = b''.join(data)

        self.pointcloud_pubs[robot_id].publish(msg)

    def publish_imu(self, robot_id: int, stamp):
        """Publish synthetic IMU data."""
        state = self.robot_states[robot_id]

        msg = Imu()
        msg.header = Header()
        msg.header.stamp = stamp.to_msg()
        msg.header.frame_id = f'robot_{robot_id+1}/imu'

        # Orientation (from yaw)
        msg.orientation.x = 0.0
        msg.orientation.y = 0.0
        msg.orientation.z = math.sin(state['yaw'] / 2)
        msg.orientation.w = math.cos(state['yaw'] / 2)

        # Angular velocity (rotating)
        msg.angular_velocity.x = 0.0
        msg.angular_velocity.y = 0.0
        msg.angular_velocity.z = 0.1  # Constant rotation

        # Linear acceleration (gravity + small noise)
        msg.linear_acceleration.x = np.random.normal(0, 0.01)
        msg.linear_acceleration.y = np.random.normal(0, 0.01)
        msg.linear_acceleration.z = 9.81 + np.random.normal(0, 0.01)

        self.imu_pubs[robot_id].publish(msg)

    def publish_odom(self, robot_id: int, stamp):
        """Publish synthetic odometry (ground truth)."""
        state = self.robot_states[robot_id]

        msg = Odometry()
        msg.header = Header()
        msg.header.stamp = stamp.to_msg()
        msg.header.frame_id = 'map'
        msg.child_frame_id = f'robot_{robot_id+1}/base_link'

        # Position
        msg.pose.pose.position.x = state['x']
        msg.pose.pose.position.y = state['y']
        msg.pose.pose.position.z = state['z']

        # Orientation
        msg.pose.pose.orientation.x = 0.0
        msg.pose.pose.orientation.y = 0.0
        msg.pose.pose.orientation.z = math.sin(state['yaw'] / 2)
        msg.pose.pose.orientation.w = math.cos(state['yaw'] / 2)

        # Velocity
        angular_speed = 0.1
        radius = 5.0
        msg.twist.twist.linear.x = radius * angular_speed
        msg.twist.twist.angular.z = angular_speed

        self.odom_pubs[robot_id].publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = TestPublisher()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
