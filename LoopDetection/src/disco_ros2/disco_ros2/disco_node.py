#!/usr/bin/env python3
"""
DiSCO (Differentiable Scan Context) Loop Detection Node for ROS 2

This is a ROS 2 port of the original DiSCO loop detection node.
Requires: PyTorch, Open3D, pygicp, numpy, scipy
"""

import os
import sys
import time
import math
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from geometry_msgs.msg import Pose
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2 as pc2

# TF transformations (install: pip install tf-transformations)
try:
    from tf_transformations import (
        translation_matrix, quaternion_matrix,
        translation_from_matrix, quaternion_from_matrix
    )
except ImportError:
    # Fallback to scipy-based implementation
    from scipy.spatial.transform import Rotation
    def translation_matrix(translation):
        T = np.eye(4)
        T[:3, 3] = translation
        return T

    def quaternion_matrix(quaternion):
        # quaternion: [x, y, z, w]
        r = Rotation.from_quat(quaternion)
        T = np.eye(4)
        T[:3, :3] = r.as_matrix()
        return T

    def translation_from_matrix(matrix):
        return matrix[:3, 3]

    def quaternion_from_matrix(matrix):
        r = Rotation.from_matrix(matrix[:3, :3])
        return r.as_quat()  # [x, y, z, w]

# Custom messages
from dislam_msgs_ros2.msg import Loop, Loops, SubMap

# Optional imports - handle gracefully if not available
TORCH_AVAILABLE = False
OPEN3D_AVAILABLE = False
PYGICP_AVAILABLE = False

try:
    import torch
    import torch.nn as nn
    TORCH_AVAILABLE = True
except ImportError:
    print("Warning: PyTorch not available. DiSCO inference disabled.")

try:
    import open3d as o3d
    OPEN3D_AVAILABLE = True
except ImportError:
    print("Warning: Open3D not available. Point cloud processing limited.")

try:
    import pygicp
    PYGICP_AVAILABLE = True
except ImportError:
    print("Warning: pygicp not available. Using Open3D ICP fallback.")


class DiSCOConfig:
    """Configuration parameters for DiSCO"""
    num_ring = 40
    num_sector = 120
    num_height = 20
    max_length = 1
    max_height = 1
    icp_max_distance = 5.0
    max_icp_iter = 50
    icp_tolerance = 0.001
    icp_fitness_score = 0.10
    FEATURE_OUTPUT_DIM = 256
    LOG_DIR = './log/polar_both_40_120_20/'
    MODEL_FILENAME = "model.ckpt"


class RobotData:
    """Container for per-robot data"""
    def __init__(self, robot_id: int):
        self.robot_id = robot_id
        self.poses = []
        self.timestamps = []
        self.point_clouds = []
        self.descriptors = []
        self.fft_results = []


class DiSCONode(Node):
    """
    DiSCO Loop Detection ROS 2 Node

    Subscribes to submap topics from multiple robots and detects
    inter-robot loop closures using DiSCO descriptors.
    """

    def __init__(self):
        super().__init__('disco_node')

        # Declare parameters
        self.declare_parameter('num_robots', 3)
        self.declare_parameter('num_ring', 40)
        self.declare_parameter('num_sector', 120)
        self.declare_parameter('num_height', 20)
        self.declare_parameter('icp_fitness_threshold', 0.10)
        self.declare_parameter('icp_max_distance', 5.0)
        self.declare_parameter('model_path', '')
        self.declare_parameter('use_gpu', True)

        # Get parameters
        self.num_robots = self.get_parameter('num_robots').value
        self.cfg = DiSCOConfig()
        self.cfg.num_ring = self.get_parameter('num_ring').value
        self.cfg.num_sector = self.get_parameter('num_sector').value
        self.cfg.num_height = self.get_parameter('num_height').value
        self.cfg.icp_fitness_score = self.get_parameter('icp_fitness_threshold').value
        self.cfg.icp_max_distance = self.get_parameter('icp_max_distance').value

        # Setup device
        self.device = None
        if TORCH_AVAILABLE:
            use_gpu = self.get_parameter('use_gpu').value
            if use_gpu and torch.cuda.is_available():
                self.device = torch.device("cuda:0")
                self.get_logger().info("Using CUDA GPU for inference")
            else:
                self.device = torch.device("cpu")
                self.get_logger().info("Using CPU for inference")

        # Initialize per-robot data storage
        self.robot_data = {}
        for i in range(self.num_robots):
            self.robot_data[i] = RobotData(i)

        # Initialize model (optional)
        self.model = None
        self.corr2soft = None
        self._load_model()

        # QoS profile for reliable communication
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=100
        )

        # Create publisher for loop closures
        self.loop_pub = self.create_publisher(Loops, '/loop_info', 10)

        # Create subscribers for each robot
        self.subscriptions = []
        for i in range(self.num_robots):
            topic = f'/robot_{i+1}/submap'
            sub = self.create_subscription(
                SubMap,
                topic,
                lambda msg, robot_id=i: self.submap_callback(msg, robot_id),
                qos_profile
            )
            self.subscriptions.append(sub)
            self.get_logger().info(f"Subscribed to {topic}")

        # Log file
        self.log_file = open("./loopinfo.txt", "w")

        self.get_logger().info("DiSCO Node initialized")

    def _load_model(self):
        """Load DiSCO model if available"""
        if not TORCH_AVAILABLE:
            self.get_logger().warn("PyTorch not available, model loading skipped")
            return

        model_path = self.get_parameter('model_path').value
        if not model_path:
            self.get_logger().warn("No model path specified, using random weights")
            return

        # Model loading would go here
        # For now, we skip actual model loading as it requires the DiSCO model files
        self.get_logger().info(f"Model path: {model_path}")

    def get_homo_matrix_from_pose_msg(self, pose: Pose) -> np.ndarray:
        """Convert Pose message to 4x4 homogeneous transformation matrix"""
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
        """Convert 4x4 homogeneous transformation matrix to Pose message"""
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
        char_a = 97  # ASCII 'a'
        key_bits = 64
        chr_bits = 8
        index_bits = key_bits - chr_bits
        outkey = char_a + robotid
        return outkey << index_bits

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
        """Get SE3 transformation matrix from x, y translation and yaw angle"""
        R = np.eye(4)
        R[:3, :3] = self.euler2rot(0, 0, yaw)
        R[:3, 3] = np.array([x, y, 0])
        return R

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

            T_matrix = gicp.align(initial_guess=init_pose)
            fitness = gicp.get_fitness_score(1.0)
            T_matrix = gicp.get_final_transformation()

            return fitness, T_matrix

        elif OPEN3D_AVAILABLE:
            # Fallback to Open3D ICP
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

    def generate_descriptor(self, point_cloud: np.ndarray) -> tuple:
        """
        Generate DiSCO descriptor for a point cloud.

        This is a simplified placeholder. The full implementation requires
        the gputransform module and trained DiSCO model.
        """
        # For now, return a simple feature based on point cloud statistics
        # This should be replaced with actual DiSCO descriptor generation
        if len(point_cloud) == 0:
            return np.zeros(self.cfg.FEATURE_OUTPUT_DIM), None

        # Simple descriptor: histogram of point positions
        # This is a placeholder - real DiSCO uses learned features
        descriptor = np.histogram(point_cloud[:, 2], bins=self.cfg.FEATURE_OUTPUT_DIM)[0]
        descriptor = descriptor.astype(np.float32)
        descriptor = descriptor / (np.linalg.norm(descriptor) + 1e-8)

        return descriptor, None  # fft_result placeholder

    def detect_loop_icp(self, robotid_current: int, idx_current: int,
                        pc_current: np.ndarray, descriptor_current: np.ndarray,
                        fft_current, robotid_candidate: int):
        """Perform loop detection and ICP verification"""
        candidate_data = self.robot_data[robotid_candidate]

        if len(candidate_data.descriptors) <= 1:
            return

        # Find nearest neighbor in descriptor space
        descriptors = np.array(candidate_data.descriptors)
        dists = np.linalg.norm(descriptors - descriptor_current.reshape(1, -1), axis=1)
        idx_match = np.argmin(dists)

        # Get initial yaw estimate (simplified - real version uses FFT correlation)
        pred_angle_rad = 0.0
        init_pose = self.get_se3(0, 0, pred_angle_rad)

        # Run ICP
        pc_matched = candidate_data.point_clouds[idx_match]
        fitness, loop_transform = self.fast_gicp(
            pc_current, pc_matched,
            max_correspondence_distance=self.cfg.icp_max_distance,
            init_pose=init_pose
        )

        self.get_logger().debug(f"ICP fitness: {fitness}")

        if fitness < self.cfg.icp_fitness_score and robotid_current != robotid_candidate:
            self.get_logger().info("Loop detected! Publishing loop closure.")

            # Create loop message
            loop_msgs = Loops()
            loop_msg = Loop()

            loop_msg.id0 = self.robotid_to_key(robotid_current) + idx_current + 1
            loop_msg.id1 = self.robotid_to_key(robotid_candidate) + idx_match + 1

            # Convert point cloud transform to frame transform
            loop_transform = np.linalg.inv(loop_transform)
            loop_msg.pose = self.get_pose_msg_from_homo_matrix(loop_transform)

            # Log to file
            line = [
                robotid_current, idx_current,
                robotid_candidate, idx_match,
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
                f"DiSCO: Loop detected between id {loop_msg.id0} and id {loop_msg.id1}"
            )
        else:
            self.get_logger().debug("ICP fitness too high or same robot, rejecting loop")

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
            self.get_logger().warn(f"Empty point cloud received from robot {robot_id}")
            return

        # Downsample point cloud
        if OPEN3D_AVAILABLE:
            pcd = o3d.geometry.PointCloud()
            pcd.points = o3d.utility.Vector3dVector(pc_list)
            pcd = pcd.voxel_down_sample(voxel_size=0.2)
            pc = np.asarray(pcd.points)
        else:
            pc = np.array(pc_list)

        # Get pose
        se3 = self.get_homo_matrix_from_pose_msg(msg.pose)

        # Generate descriptor
        start_time = time.time()
        descriptor, fft_result = self.generate_descriptor(pc)
        elapsed = time.time() - start_time
        self.get_logger().debug(f"Descriptor generation time: {elapsed:.3f}s")

        # Detect loops with other robots
        for candidate_id in range(self.num_robots):
            if candidate_id != robot_id:
                self.detect_loop_icp(
                    robot_id, idx_current, pc, descriptor, fft_result, candidate_id
                )

        # Store data
        robot_data.poses.append(se3)
        robot_data.timestamps.append(timestamp)
        robot_data.point_clouds.append(pc)
        robot_data.descriptors.append(descriptor)
        robot_data.fft_results.append(fft_result)

    def destroy_node(self):
        """Cleanup on node shutdown"""
        self.log_file.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)

    node = DiSCONode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
