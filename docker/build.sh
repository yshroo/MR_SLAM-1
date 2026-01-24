#!/bin/bash
# Build script for MR_SLAM in Docker

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MR_SLAM_DIR="$(dirname "$SCRIPT_DIR")"

# Default values
ROS_VERSION=${ROS_VERSION:-1}
BUILD_TYPE=${BUILD_TYPE:-Release}
BUILD_TESTS=${BUILD_TESTS:-ON}
BUILD_ROS_ADAPTER=${BUILD_ROS_ADAPTER:-ON}

echo "=== MR_SLAM Docker Build ==="
echo "ROS Version: $ROS_VERSION"
echo "Build Type: $BUILD_TYPE"
echo "Build Tests: $BUILD_TESTS"
echo "Build ROS Adapter: $BUILD_ROS_ADAPTER"
echo "=========================="

# Source ROS
if [ "$ROS_VERSION" = "1" ]; then
    source /opt/ros/noetic/setup.bash
    USE_ROS2=OFF
else
    source /opt/ros/humble/setup.bash
    USE_ROS2=ON
fi

# Create build directory
mkdir -p /workspace/build
cd /workspace/build

# Configure
cmake /workspace/MR_SLAM \
    -DCMAKE_BUILD_TYPE=$BUILD_TYPE \
    -DUSE_ROS2=$USE_ROS2 \
    -DBUILD_TESTS=$BUILD_TESTS \
    -DBUILD_ROS_ADAPTER=$BUILD_ROS_ADAPTER

# Build
make -j$(nproc)

# Run tests if enabled
if [ "$BUILD_TESTS" = "ON" ]; then
    echo ""
    echo "=== Running Tests ==="
    ctest --output-on-failure
fi

echo ""
echo "=== Build Complete ==="

# Legacy command for original Dockerfile
# sudo docker build --network host -t mrslam:noetic .
