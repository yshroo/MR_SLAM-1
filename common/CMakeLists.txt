# MR_SLAM Common Libraries
# Platform-independent abstraction layers

add_subdirectory(platform_adapter)
add_subdirectory(gpu_adapter)

# ROS adapter is optional (requires ROS)
option(BUILD_ROS_ADAPTER "Build ROS adapter (requires ROS)" OFF)
if(BUILD_ROS_ADAPTER)
    add_subdirectory(ros_adapter)
endif()
