#!/usr/bin/env python3
"""
Base class for loop detection nodes (RING, RING++, Scan Context)

This module provides common functionality for place recognition and
loop closure detection in multi-robot SLAM systems.
"""

import os
import sys
import time
import numpy as np
from abc import ABC, abstractmethod

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from geometry_msgs.msg import Pose
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2 as pc2

# TF transformations
try:
    from tf_transformations import (
        translation_matrix, quaternion_matrix,
        translation_from_matrix, quaternion_from_matrix
    )
except ImportError:
    from scipy.spatial.transform import Rotation
    def translation_matrix(translation):
        T = np.eye(4)
        T[:3, 3] = translation
        return T

    def quaternion_matrix(quaternion):
        r = Rotation.from_quat(quaternion)
        T = np.eye(4)
        T[:3, :3] = r.as_matrix()
        return T

    def translation_from_matrix(matrix):
        return matrix[:3, 3]

    def quaternion_from_matrix(matrix):
        r = Rotation.from_matrix(matrix[:3, :3])
        return r.as_quat()

# Custom messages
from dislam_msgs_ros2.msg import Loop, Loops, SubMap

# Optional imports
TORCH_AVAILABLE = False
OPEN3D_AVAILABLE = False
PYGICP_AVAILABLE = False

try:
    import torch
    TORCH_AVAILABLE = True
except ImportError:
    print("Warning: PyTorch not available.")

try:
    import open3d as o3d
    OPEN3D_AVAILABLE = True
except ImportError:
    print("Warning: Open3D not available.")

try:
    import pygicp
    PYGICP_AVAILABLE = True
except ImportError:
    print("Warning: pygicp not available.")


class LoopDetectionConfig:
    """Configuration parameters for loop detection"""
    num_ring = 120
    num_sector = 120
    num_height = 1
    max_length = 1
    max_height = 1
    dist_threshold = 0.50
    icp_max_distance = 5.0
    max_icp_iter = 100
    icp_tolerance = 0.001
    icp_fitness_score = 0.13
    num_icp_points = 6000


class RobotData:
    """Container for per-robot data"""
    def __init__(self, robot_id: int):
        self.robot_id = robot_id
        self.poses = []
        self.timestamps = []
        self.point_clouds = []
        self.descriptors = []
        self.aux_descriptors = []  # For TIRING, etc.


class LoopDetectionNode(Node, ABC):
    """
    Base class for loop detection ROS 2 nodes.

    Provides common functionality for:
    - Multi-robot submap subscription
    - Point cloud processing
    - ICP registration
    - Loop closure publishing
    """

    def __init__(self, node_name: str):
        super().__init__(node_name)

        # Declare common parameters
        self.declare_parameter('num_robots', 3)
        self.declare_parameter('num_ring', 120)
        self.declare_parameter('num_sector', 120)
        self.declare_parameter('dist_threshold', 0.50)
        self.declare_parameter('icp_fitness_threshold', 0.13)
        self.declare_parameter('icp_max_distance', 5.0)
        self.declare_parameter('use_gpu', True)

        # Get parameters
        self.num_robots = self.get_parameter('num_robots').value
        self.cfg = LoopDetectionConfig()
        self.cfg.num_ring = self.get_parameter('num_ring').value
        self.cfg.num_sector = self.get_parameter('num_sector').value
        self.cfg.dist_threshold = self.get_parameter('dist_threshold').value
        self.cfg.icp_fitness_score = self.get_parameter('icp_fitness_threshold').value
        self.cfg.icp_max_distance = self.get_parameter('icp_max_distance').value

        # Setup device
        self.device = None
        if TORCH_AVAILABLE:
            use_gpu = self.get_parameter('use_gpu').value
            if use_gpu and torch.cuda.is_available():
                self.device = torch.device("cuda:0")
                self.get_logger().info("Using CUDA GPU")
            else:
                self.device = torch.device("cpu")
                self.get_logger().info("Using CPU")

        # Initialize per-robot data storage
        self.robot_data = {}
        for i in range(self.num_robots):
            self.robot_data[i] = RobotData(i)

        # QoS profile
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=100
        )

        # Create publisher
        self.loop_pub = self.create_publisher(Loops, '/loop_info', 10)

        # Create subscribers
        self._submap_subs = []
        for i in range(self.num_robots):
            topic = f'/robot_{i+1}/submap'
            sub = self.create_subscription(
                SubMap,
                topic,
                lambda msg, robot_id=i: self.submap_callback(msg, robot_id),
                qos_profile
            )
            self._submap_subs.append(sub)
            self.get_logger().info(f"Subscribed to {topic}")

        # Log file
        self.log_file = open("./loopinfo.txt", "w")

        self.get_logger().info(f"{node_name} initialized")

    def euler2rot(self, roll: float, pitch: float, yaw: float) -> np.ndarray:
        """Convert Euler angles to rotation matrix"""
        R_x = np.array([
            [1, 0, 0],
            [0, np.cos(roll), -np.sin(roll)],
            [0, np.sin(roll), np.cos(roll)]
        ])
        R_y = np.array([
            [np.cos(pitch), 0, np.sin(pitch)],
            [0, 1, 0],
            [-np.sin(pitch), 0, np.cos(pitch)]
        ])
        R_z = np.array([
            [np.cos(yaw), -np.sin(yaw), 0],
            [np.sin(yaw), np.cos(yaw), 0],
            [0, 0, 1]
        ])
        return np.dot(R_z, np.dot(R_y, R_x))

    def get_se3(self, x: float, y: float, yaw: float) -> np.ndarray:
        """Get SE3 transformation matrix"""
        R = np.eye(4)
        R[:3, :3] = self.euler2rot(0, 0, yaw)
        R[0, 3] = x
        R[1, 3] = y
        return R

    def get_homo_matrix_from_pose_msg(self, pose: Pose) -> np.ndarray:
        """Convert Pose message to 4x4 homogeneous matrix"""
        trans = translation_matrix((
            pose.position.x,
            pose.position.y,
            pose.position.z
        ))
        rot = quaternion_matrix((
            pose.orientation.x,
            pose.orientation.y,
            pose.orientation.z,
            pose.orientation.w
        ))
        return np.dot(trans, rot)

    def get_pose_msg_from_homo_matrix(self, se3: np.ndarray) -> Pose:
        """Convert 4x4 homogeneous matrix to Pose message"""
        pose = Pose()
        trans = translation_from_matrix(se3)
        quat = quaternion_from_matrix(se3)

        pose.position.x = float(trans[0])
        pose.position.y = float(trans[1])
        pose.position.z = float(trans[2])
        pose.orientation.x = float(quat[0])
        pose.orientation.y = float(quat[1])
        pose.orientation.z = float(quat[2])
        pose.orientation.w = float(quat[3])

        return pose

    def robotid_to_key(self, robotid: int) -> int:
        """Convert robot ID to GTSAM-style key"""
        char_a = 97
        key_bits = 64
        chr_bits = 8
        index_bits = key_bits - chr_bits
        outkey = char_a + robotid
        return outkey << index_bits

    def fast_gicp(self, source: np.ndarray, target: np.ndarray,
                  max_correspondence_distance: float = 1.0,
                  init_pose: np.ndarray = None) -> tuple:
        """Apply ICP using fast_gicp"""
        if init_pose is None:
            init_pose = np.eye(4)

        if PYGICP_AVAILABLE:
            source_ds = pygicp.downsample(source, 0.2)
            target_ds = pygicp.downsample(target, 0.2)

            gicp = pygicp.FastGICP()
            gicp.set_input_target(target_ds)
            gicp.set_input_source(source_ds)
            gicp.set_num_threads(4)
            gicp.set_max_correspondence_distance(max_correspondence_distance)

            gicp.align(initial_guess=init_pose)
            fitness = gicp.get_fitness_score(1.0)
            T_matrix = gicp.get_final_transformation()

            return fitness, T_matrix

        elif OPEN3D_AVAILABLE:
            source_pcd = o3d.geometry.PointCloud()
            source_pcd.points = o3d.utility.Vector3dVector(source)
            target_pcd = o3d.geometry.PointCloud()
            target_pcd.points = o3d.utility.Vector3dVector(target)

            result = o3d.pipelines.registration.registration_icp(
                source_pcd, target_pcd, max_correspondence_distance, init_pose,
                o3d.pipelines.registration.TransformationEstimationPointToPoint()
            )
            return result.fitness, result.transformation

        else:
            self.get_logger().error("No ICP implementation available")
            return 1.0, np.eye(4)

    def load_pc_infer(self, pc: np.ndarray) -> np.ndarray:
        """Preprocess point cloud for inference"""
        pc = np.array(pc, dtype=np.float32)

        x_condition = np.abs(pc[..., 0]) < 70.
        y_condition = np.abs(pc[..., 1]) < 70.
        z_condition1 = pc[..., 2] < 30.
        z_condition2 = pc[..., 2] > 0.

        conditions_1 = np.bitwise_and(x_condition, y_condition)
        conditions_2 = np.bitwise_and(z_condition1, z_condition2)
        conditions = np.bitwise_and(conditions_1, conditions_2)

        hits = pc[conditions]

        if len(hits) > 0:
            hits[..., 0] = hits[..., 0] / 70.
            hits[..., 1] = hits[..., 1] / 70.
            hits[..., 2] = hits[..., 2] / 30.

        return hits

    @abstractmethod
    def generate_descriptor(self, point_cloud: np.ndarray) -> tuple:
        """
        Generate descriptor for a point cloud.
        Must be implemented by subclasses.

        Returns:
            tuple: (descriptor, auxiliary_descriptor)
        """
        pass

    @abstractmethod
    def compute_distance(self, desc1, desc2) -> tuple:
        """
        Compute distance between two descriptors.
        Must be implemented by subclasses.

        Returns:
            tuple: (distance, angle)
        """
        pass

    def detect_loop_icp(self, robotid_current: int, idx_current: int,
                        pc_current: np.ndarray, desc_current,
                        aux_desc_current, robotid_candidate: int):
        """Perform loop detection with ICP verification"""
        candidate_data = self.robot_data[robotid_candidate]

        if len(candidate_data.descriptors) == 0:
            return

        # Find matches based on descriptor distance
        matching_indices = []
        matching_dists = []
        matching_angles = []

        for idx in range(len(candidate_data.descriptors)):
            dist, angle = self.compute_distance(
                aux_desc_current, candidate_data.aux_descriptors[idx]
            )
            if dist < self.cfg.dist_threshold:
                matching_indices.append(idx)
                matching_dists.append(dist)
                matching_angles.append(angle)

        if len(matching_dists) == 0:
            self.get_logger().debug("No loop candidate found")
            return

        # Get best match
        sorted_indices = np.argsort(matching_dists)
        best_idx = sorted_indices[0]
        idx_matched = matching_indices[best_idx]
        angle_matched = matching_angles[best_idx]

        self.get_logger().info(f"Best match distance: {matching_dists[best_idx]:.4f}")

        # Compute initial pose from angle
        angle_rad = angle_matched * 2 * np.pi / self.cfg.num_ring
        init_pose = np.linalg.inv(self.get_se3(0, 0, angle_rad))

        # Run ICP
        pc_matched = candidate_data.point_clouds[idx_matched]
        start_time = time.time()
        fitness, loop_transform = self.fast_gicp(
            pc_current, pc_matched,
            max_correspondence_distance=self.cfg.icp_max_distance,
            init_pose=init_pose
        )
        elapsed = time.time() - start_time

        self.get_logger().info(f"ICP fitness: {fitness:.4f}, time: {elapsed:.3f}s")

        if fitness < self.cfg.icp_fitness_score and robotid_current != robotid_candidate:
            self.get_logger().info("Loop accepted!")

            loop_msgs = Loops()
            loop_msg = Loop()

            loop_msg.id0 = self.robotid_to_key(robotid_current) + idx_current + 1
            loop_msg.id1 = self.robotid_to_key(robotid_candidate) + idx_matched + 1

            # Convert point cloud transform to frame transform
            loop_transform = np.linalg.inv(loop_transform)
            loop_msg.pose = self.get_pose_msg_from_homo_matrix(loop_transform)

            # Log to file
            line = [
                robotid_current, idx_current,
                robotid_candidate, idx_matched,
                loop_msg.pose.position.x,
                loop_msg.pose.position.y,
                loop_msg.pose.position.z,
                loop_msg.pose.orientation.x,
                loop_msg.pose.orientation.y,
                loop_msg.pose.orientation.z,
                loop_msg.pose.orientation.w
            ]
            self.log_file.write(' '.join(str(i) for i in line) + '\n')

            loop_msgs.loops.append(loop_msg)
            self.loop_pub.publish(loop_msgs)

            self.get_logger().info(
                f"Loop detected: {loop_msg.id0} <-> {loop_msg.id1}"
            )
        else:
            self.get_logger().debug("Loop rejected (fitness too high or same robot)")

    def submap_callback(self, msg: SubMap, robot_id: int):
        """Process incoming submap message"""
        robot_data = self.robot_data[robot_id]
        idx_current = len(robot_data.point_clouds)
        timestamp = msg.keyframe_pc.header.stamp

        # Extract point cloud
        pc_list = []
        for point in pc2.read_points(msg.keyframe_pc, skip_nans=True,
                                      field_names=("x", "y", "z")):
            pc_list.append([point[0], point[1], point[2]])

        if len(pc_list) == 0:
            self.get_logger().warn(f"Empty point cloud from robot {robot_id}")
            return

        # Downsample
        if OPEN3D_AVAILABLE:
            pcd = o3d.geometry.PointCloud()
            pcd.points = o3d.utility.Vector3dVector(pc_list)
            pcd = pcd.voxel_down_sample(voxel_size=0.2)
            pc = np.asarray(pcd.points)
        else:
            pc = np.array(pc_list)

        # Normalize for descriptor generation
        pc_normalized = self.load_pc_infer(pc)

        # Get pose
        se3 = self.get_homo_matrix_from_pose_msg(msg.pose)

        # Generate descriptors
        start_time = time.time()
        descriptor, aux_descriptor = self.generate_descriptor(pc_normalized)
        elapsed = time.time() - start_time
        self.get_logger().debug(f"Descriptor time: {elapsed:.3f}s")

        # Detect loops with other robots
        for candidate_id in range(self.num_robots):
            if candidate_id != robot_id:
                self.detect_loop_icp(
                    robot_id, idx_current, pc, descriptor,
                    aux_descriptor, candidate_id
                )

        # Store data
        robot_data.poses.append(se3)
        robot_data.timestamps.append(timestamp)
        robot_data.point_clouds.append(pc)
        robot_data.descriptors.append(descriptor)
        robot_data.aux_descriptors.append(aux_descriptor)

    def destroy_node(self):
        """Cleanup on shutdown"""
        self.log_file.close()
        super().destroy_node()
