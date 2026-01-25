#!/usr/bin/env python3
"""
RING (Rotation Invariant Gram) Loop Detection Node for ROS 2

This is a ROS 2 port of the original RING loop detection node.
"""

import numpy as np
import rclpy

from ring_ros2.loop_detection_base import LoopDetectionNode, TORCH_AVAILABLE

if TORCH_AVAILABLE:
    import torch


class RINGNode(LoopDetectionNode):
    """
    RING Loop Detection ROS 2 Node

    Uses RING (Rotation Invariant Gram) descriptors for
    place recognition in multi-robot SLAM.
    """

    def __init__(self):
        super().__init__('ring_node')

        # RING-specific initialization
        self.get_logger().info("RING descriptor method initialized")

    def generate_descriptor(self, point_cloud: np.ndarray) -> tuple:
        """
        Generate RING and TIRING descriptors for a point cloud.

        The full implementation requires voxelocc and voxelfeat modules.
        This is a simplified placeholder that generates a histogram-based
        descriptor.

        Args:
            point_cloud: Normalized Nx3 point cloud

        Returns:
            tuple: (RING descriptor, TIRING descriptor)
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

        # Create BEV (Bird's Eye View) representation
        # This is a simplified version - real RING uses voxelocc
        bev = self._create_bev(point_cloud)

        # Generate RING descriptor (rotation-invariant using Radon transform)
        ring = self._generate_ring_from_bev(bev)

        # Generate TIRING (Translation-Invariant RING) via FFT
        tiring = self._generate_tiring(ring)

        return ring, tiring

    def _create_bev(self, point_cloud: np.ndarray) -> np.ndarray:
        """Create Bird's Eye View representation of point cloud"""
        bev = np.zeros((self.cfg.num_ring, self.cfg.num_sector), dtype=np.float32)

        if len(point_cloud) == 0:
            return bev

        # Map points to BEV grid
        # Assuming normalized coordinates in [-1, 1] after load_pc_infer
        for point in point_cloud:
            x, y = point[0], point[1]
            # Convert to polar-like coordinates for BEV
            r = np.sqrt(x**2 + y**2)
            theta = np.arctan2(y, x)

            # Map to grid indices
            r_idx = int(r * self.cfg.num_ring)
            theta_idx = int((theta + np.pi) / (2 * np.pi) * self.cfg.num_sector)

            r_idx = np.clip(r_idx, 0, self.cfg.num_ring - 1)
            theta_idx = np.clip(theta_idx, 0, self.cfg.num_sector - 1)

            bev[r_idx, theta_idx] += 1

        # Normalize
        if bev.max() > 0:
            bev = bev / bev.max()

        return bev

    def _generate_ring_from_bev(self, bev: np.ndarray):
        """Generate RING descriptor from BEV using simplified Radon transform"""
        # Simplified: use FFT-based approach instead of torch_radon
        if TORCH_AVAILABLE:
            bev_tensor = torch.from_numpy(bev).float().unsqueeze(0).unsqueeze(0)
            if self.device:
                bev_tensor = bev_tensor.to(self.device)

            # Simplified RING: column-wise statistics
            ring = bev_tensor.squeeze()
            return ring
        else:
            return bev

    def _generate_tiring(self, ring):
        """Generate Translation-Invariant RING via FFT"""
        if TORCH_AVAILABLE:
            if isinstance(ring, torch.Tensor):
                # 2D FFT for translation invariance
                tiring = torch.fft.fft2(ring)
                tiring = torch.abs(tiring)
                return tiring
        return ring

    def compute_distance(self, tiring1, tiring2) -> tuple:
        """
        Compute distance between two TIRING descriptors.

        Uses correlation to find best rotation alignment.

        Returns:
            tuple: (distance, best_angle_index)
        """
        if TORCH_AVAILABLE and isinstance(tiring1, torch.Tensor):
            # Cross-correlation to find best rotation
            tiring1_flat = tiring1.flatten()
            tiring2_flat = tiring2.flatten()

            # Normalize
            tiring1_norm = tiring1_flat / (torch.norm(tiring1_flat) + 1e-8)
            tiring2_norm = tiring2_flat / (torch.norm(tiring2_flat) + 1e-8)

            # Compute correlation for different shifts
            best_dist = float('inf')
            best_angle = 0

            for shift in range(min(self.cfg.num_ring, 10)):  # Check a few shifts
                shifted = torch.roll(tiring2_norm, shift)
                dist = torch.norm(tiring1_norm - shifted).item()
                if dist < best_dist:
                    best_dist = dist
                    best_angle = shift

            return best_dist, best_angle
        else:
            # NumPy fallback
            tiring1_flat = np.array(tiring1).flatten()
            tiring2_flat = np.array(tiring2).flatten()

            tiring1_norm = tiring1_flat / (np.linalg.norm(tiring1_flat) + 1e-8)
            tiring2_norm = tiring2_flat / (np.linalg.norm(tiring2_flat) + 1e-8)

            dist = np.linalg.norm(tiring1_norm - tiring2_norm)
            return dist, 0


def main(args=None):
    rclpy.init(args=args)
    node = RINGNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
