#!/usr/bin/env python3
"""
Scan Context Loop Detection Node for ROS 2

Scan Context is a classic place recognition method using ring-sector encoding.
"""

import numpy as np
import rclpy

from ring_ros2.loop_detection_base import LoopDetectionNode, TORCH_AVAILABLE

if TORCH_AVAILABLE:
    import torch


class ScanContextNode(LoopDetectionNode):
    """
    Scan Context Loop Detection ROS 2 Node

    Uses Scan Context descriptors for place recognition.
    """

    def __init__(self):
        super().__init__('scan_context_node')

        # Scan Context specific parameters
        self.declare_parameter('max_range', 80.0)
        self.max_range = self.get_parameter('max_range').value

        self.get_logger().info("Scan Context descriptor method initialized")

    def generate_descriptor(self, point_cloud: np.ndarray) -> tuple:
        """
        Generate Scan Context descriptor for a point cloud.

        Scan Context encodes the max height in each ring-sector bin.
        """
        # Create Scan Context (ring x sector grid with max height)
        sc = self._create_scan_context(point_cloud)

        # Ring key for fast retrieval (row-wise mean)
        ring_key = self._create_ring_key(sc)

        if TORCH_AVAILABLE:
            sc = torch.from_numpy(sc).float()
            ring_key = torch.from_numpy(ring_key).float()
            if self.device:
                sc = sc.to(self.device)
                ring_key = ring_key.to(self.device)

        return sc, ring_key

    def _create_scan_context(self, point_cloud: np.ndarray) -> np.ndarray:
        """
        Create Scan Context descriptor.

        Scan Context is a 2D grid (ring x sector) encoding max height.
        """
        sc = np.zeros((self.cfg.num_ring, self.cfg.num_sector), dtype=np.float32)

        if len(point_cloud) == 0:
            return sc

        # De-normalize if needed (assuming normalized in [-1, 1])
        points = point_cloud.copy()
        if points.max() <= 1.0:
            points[:, :2] *= 70.0  # Restore original scale
            if points.shape[1] > 2:
                points[:, 2] *= 30.0

        for point in points:
            x, y = point[0], point[1]
            z = point[2] if len(point) > 2 else 0

            # Compute range and azimuth
            r = np.sqrt(x**2 + y**2)
            if r > self.max_range:
                continue

            theta = np.arctan2(y, x)  # [-pi, pi]

            # Map to grid indices
            # Ring: based on range
            r_idx = int(r / self.max_range * self.cfg.num_ring)
            # Sector: based on azimuth
            theta_idx = int((theta + np.pi) / (2 * np.pi) * self.cfg.num_sector)

            r_idx = np.clip(r_idx, 0, self.cfg.num_ring - 1)
            theta_idx = np.clip(theta_idx, 0, self.cfg.num_sector - 1)

            # Store max height
            if z > sc[r_idx, theta_idx]:
                sc[r_idx, theta_idx] = z

        return sc

    def _create_ring_key(self, sc: np.ndarray) -> np.ndarray:
        """Create ring key for fast candidate retrieval"""
        # Ring key is the mean of each row
        ring_key = np.mean(sc, axis=1)
        return ring_key

    def compute_distance(self, ring_key1, ring_key2) -> tuple:
        """
        Compute distance between Scan Context descriptors.

        Uses ring key correlation to find best column shift.
        """
        if TORCH_AVAILABLE and isinstance(ring_key1, torch.Tensor):
            rk1 = ring_key1.cpu().numpy()
            rk2 = ring_key2.cpu().numpy()
        else:
            rk1 = np.array(ring_key1)
            rk2 = np.array(ring_key2)

        # Normalize
        rk1 = rk1 / (np.linalg.norm(rk1) + 1e-8)
        rk2 = rk2 / (np.linalg.norm(rk2) + 1e-8)

        # Simple distance
        dist = np.linalg.norm(rk1 - rk2)

        # For Scan Context, angle estimation requires full SC comparison
        # Simplified: just return 0 for angle
        return dist, 0

    def _compute_sc_distance(self, sc1, sc2) -> tuple:
        """
        Compute full Scan Context distance with column shift search.

        This is called after ring key filtering for final verification.
        """
        if TORCH_AVAILABLE and isinstance(sc1, torch.Tensor):
            sc1_np = sc1.cpu().numpy()
            sc2_np = sc2.cpu().numpy()
        else:
            sc1_np = np.array(sc1)
            sc2_np = np.array(sc2)

        best_dist = float('inf')
        best_shift = 0

        # Search over column shifts
        for shift in range(self.cfg.num_sector):
            sc2_shifted = np.roll(sc2_np, shift, axis=1)

            # Column-wise cosine distance
            dist = 0
            for j in range(self.cfg.num_sector):
                col1 = sc1_np[:, j]
                col2 = sc2_shifted[:, j]
                norm1 = np.linalg.norm(col1)
                norm2 = np.linalg.norm(col2)
                if norm1 > 0 and norm2 > 0:
                    cos_sim = np.dot(col1, col2) / (norm1 * norm2)
                    dist += 1 - cos_sim

            dist /= self.cfg.num_sector

            if dist < best_dist:
                best_dist = dist
                best_shift = shift

        # Convert shift to angle
        angle = best_shift * 2 * np.pi / self.cfg.num_sector
        return best_dist, angle


def main(args=None):
    rclpy.init(args=args)
    node = ScanContextNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
