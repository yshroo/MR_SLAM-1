#!/usr/bin/env python3
"""
RING++ Loop Detection Node for ROS 2

RING++ extends RING with improved rotation and translation estimation.
"""

import numpy as np
import rclpy

from ring_ros2.loop_detection_base import LoopDetectionNode, TORCH_AVAILABLE

if TORCH_AVAILABLE:
    import torch


class RINGPlusPlusNode(LoopDetectionNode):
    """
    RING++ Loop Detection ROS 2 Node

    Enhanced version of RING with better pose estimation.
    """

    def __init__(self):
        super().__init__('ring_plusplus_node')

        # Additional RING++ parameters
        self.declare_parameter('use_fpfh', True)
        self.use_fpfh = self.get_parameter('use_fpfh').value

        self.get_logger().info("RING++ descriptor method initialized")

    def generate_descriptor(self, point_cloud: np.ndarray) -> tuple:
        """
        Generate RING++ descriptors for a point cloud.

        RING++ uses enhanced BEV representation with multiple height layers.
        """
        if len(point_cloud) == 0:
            ring = np.zeros((self.cfg.num_ring, self.cfg.num_sector))
            tiring = np.zeros((self.cfg.num_ring, self.cfg.num_sector))
            if TORCH_AVAILABLE:
                ring = torch.from_numpy(ring).float()
                tiring = torch.from_numpy(tiring).float()
                if self.device:
                    ring = ring.to(self.device)
                    tiring = tiring.to(self.device)
            return ring, tiring

        # Create enhanced BEV with height encoding
        bev = self._create_enhanced_bev(point_cloud)

        # Generate RING++ descriptor
        ring = self._generate_ring_plusplus(bev)

        # Generate TIRING for rotation invariance
        tiring = self._generate_tiring(ring)

        return ring, tiring

    def _create_enhanced_bev(self, point_cloud: np.ndarray) -> np.ndarray:
        """Create enhanced BEV with max height encoding"""
        bev = np.zeros((self.cfg.num_ring, self.cfg.num_sector), dtype=np.float32)
        height_map = np.full((self.cfg.num_ring, self.cfg.num_sector), -np.inf)

        if len(point_cloud) == 0:
            return bev

        for point in point_cloud:
            x, y, z = point[0], point[1], point[2] if len(point) > 2 else 0

            r = np.sqrt(x**2 + y**2)
            theta = np.arctan2(y, x)

            r_idx = int(r * self.cfg.num_ring)
            theta_idx = int((theta + np.pi) / (2 * np.pi) * self.cfg.num_sector)

            r_idx = np.clip(r_idx, 0, self.cfg.num_ring - 1)
            theta_idx = np.clip(theta_idx, 0, self.cfg.num_sector - 1)

            # Store max height
            if z > height_map[r_idx, theta_idx]:
                height_map[r_idx, theta_idx] = z

            bev[r_idx, theta_idx] += 1

        # Combine occupancy and height
        valid_mask = height_map > -np.inf
        bev[valid_mask] = height_map[valid_mask]

        if bev.max() > 0:
            bev = bev / bev.max()

        return bev

    def _generate_ring_plusplus(self, bev: np.ndarray):
        """Generate RING++ descriptor"""
        if TORCH_AVAILABLE:
            bev_tensor = torch.from_numpy(bev).float()
            if self.device:
                bev_tensor = bev_tensor.to(self.device)
            return bev_tensor
        return bev

    def _generate_tiring(self, ring):
        """Generate Translation-Invariant descriptor via FFT"""
        if TORCH_AVAILABLE and isinstance(ring, torch.Tensor):
            tiring = torch.fft.fft2(ring)
            tiring = torch.abs(tiring)
            return tiring
        return ring

    def compute_distance(self, tiring1, tiring2) -> tuple:
        """Compute distance between RING++ descriptors"""
        if TORCH_AVAILABLE and isinstance(tiring1, torch.Tensor):
            tiring1_flat = tiring1.flatten()
            tiring2_flat = tiring2.flatten()

            tiring1_norm = tiring1_flat / (torch.norm(tiring1_flat) + 1e-8)
            tiring2_norm = tiring2_flat / (torch.norm(tiring2_flat) + 1e-8)

            best_dist = float('inf')
            best_angle = 0

            for shift in range(min(self.cfg.num_ring, 10)):
                shifted = torch.roll(tiring2_norm, shift)
                dist = torch.norm(tiring1_norm - shifted).item()
                if dist < best_dist:
                    best_dist = dist
                    best_angle = shift

            return best_dist, best_angle
        else:
            tiring1_flat = np.array(tiring1).flatten()
            tiring2_flat = np.array(tiring2).flatten()

            tiring1_norm = tiring1_flat / (np.linalg.norm(tiring1_flat) + 1e-8)
            tiring2_norm = tiring2_flat / (np.linalg.norm(tiring2_flat) + 1e-8)

            dist = np.linalg.norm(tiring1_norm - tiring2_norm)
            return dist, 0


def main(args=None):
    rclpy.init(args=args)
    node = RINGPlusPlusNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
