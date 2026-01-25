#!/bin/bash
# MR_SLAM ROS 2 Environment Setup Script
# Usage: source setup_ros2.sh

# Initialize conda
if [ -f ~/miniforge3/etc/profile.d/conda.sh ]; then
    source ~/miniforge3/etc/profile.d/conda.sh
fi

# Activate ROS 2 environment
conda activate mr_slam_ros2

# Set base paths
MR_SLAM_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# Set AMENT_PREFIX_PATH for all workspaces
export AMENT_PREFIX_PATH="${MR_SLAM_DIR}/Mapping/install/mr_slam_ros2"
export AMENT_PREFIX_PATH="${MR_SLAM_DIR}/Mapping/install/global_manager_ros2:${AMENT_PREFIX_PATH}"
export AMENT_PREFIX_PATH="${MR_SLAM_DIR}/Mapping/install/costmap_converter_ros2:${AMENT_PREFIX_PATH}"
export AMENT_PREFIX_PATH="${MR_SLAM_DIR}/Mapping/install/dislam_msgs_ros2:${AMENT_PREFIX_PATH}"
export AMENT_PREFIX_PATH="${MR_SLAM_DIR}/Localization/install/fast_lio_ros2:${AMENT_PREFIX_PATH}"
export AMENT_PREFIX_PATH="${MR_SLAM_DIR}/LoopDetection/install/disco_ros2:${AMENT_PREFIX_PATH}"
export AMENT_PREFIX_PATH="${MR_SLAM_DIR}/LoopDetection/install/ring_ros2:${AMENT_PREFIX_PATH}"
export AMENT_PREFIX_PATH="${CONDA_PREFIX}:${AMENT_PREFIX_PATH}"

# Set Python path for custom packages
export PYTHONPATH="${MR_SLAM_DIR}/LoopDetection/install/disco_ros2/lib/python3.11/site-packages:${PYTHONPATH}"
export PYTHONPATH="${MR_SLAM_DIR}/LoopDetection/install/ring_ros2/lib/python3.11/site-packages:${PYTHONPATH}"
export PYTHONPATH="${MR_SLAM_DIR}/Mapping/install/dislam_msgs_ros2/lib/python3.11/site-packages:${PYTHONPATH}"

# Set library paths for macOS
export DYLD_LIBRARY_PATH="${CONDA_PREFIX}/lib:${DYLD_LIBRARY_PATH}"
export DYLD_LIBRARY_PATH="${MR_SLAM_DIR}/Mapping/install/dislam_msgs_ros2/lib:${DYLD_LIBRARY_PATH}"
export DYLD_LIBRARY_PATH="${MR_SLAM_DIR}/Mapping/install/global_manager_ros2/lib:${DYLD_LIBRARY_PATH}"

# Set ROS 2 domain ID (optional, for multi-machine setup)
# export ROS_DOMAIN_ID=0

echo "MR_SLAM ROS 2 environment loaded"
echo "Available commands:"
echo "  ros2 launch mr_slam_ros2 system.launch.py  - Full system"
echo "  ros2 launch mr_slam_ros2 bringup.launch.py - Central system only"
echo "  ros2 launch mr_slam_ros2 robot.launch.py   - Single robot"
