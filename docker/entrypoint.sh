#!/bin/bash
set -e

# Source ROS setup
if [ -f "/opt/ros/noetic/setup.bash" ]; then
    source /opt/ros/noetic/setup.bash
    echo "Sourced ROS Noetic"
elif [ -f "/opt/ros/humble/setup.bash" ]; then
    source /opt/ros/humble/setup.bash
    echo "Sourced ROS 2 Humble"
fi

# Source workspace if built
if [ -f "/workspace/devel/setup.bash" ]; then
    source /workspace/devel/setup.bash
    echo "Sourced catkin workspace"
elif [ -f "/workspace/install/setup.bash" ]; then
    source /workspace/install/setup.bash
    echo "Sourced colcon workspace"
fi

exec "$@"
