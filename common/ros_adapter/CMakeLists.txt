# ROS Adapter Library
# Provides abstraction layer for ROS 1/ROS 2 compatibility

# Check for ROS
if(USE_ROS2)
    find_package(rclcpp QUIET)
    find_package(std_msgs QUIET)
    find_package(sensor_msgs QUIET)
    find_package(geometry_msgs QUIET)
    find_package(nav_msgs QUIET)

    if(NOT rclcpp_FOUND)
        message(WARNING "ROS 2 (rclcpp) not found - ROS adapter will not be built")
        return()
    endif()

    set(ROS_FOUND TRUE)
    set(ROS_VERSION 2)
else()
    find_package(roscpp QUIET)
    find_package(std_msgs QUIET)
    find_package(sensor_msgs QUIET)
    find_package(geometry_msgs QUIET)
    find_package(nav_msgs QUIET)

    if(NOT roscpp_FOUND)
        message(WARNING "ROS 1 (roscpp) not found - ROS adapter will not be built")
        return()
    endif()

    set(ROS_FOUND TRUE)
    set(ROS_VERSION 1)
endif()

message(STATUS "Building ROS adapter for ROS ${ROS_VERSION}")

# Common sources (headers)
set(ROS_ADAPTER_HEADERS
    include/ros_adapter/node.hpp
    include/ros_adapter/publisher.hpp
    include/ros_adapter/subscriber.hpp
    include/ros_adapter/time.hpp
    include/ros_adapter/message_types.hpp
)

# Build the appropriate implementation
if(USE_ROS2)
    add_library(ros_adapter
        src/ros2_impl.cpp
    )
    target_compile_definitions(ros_adapter PUBLIC MR_SLAM_ROS2)
    target_link_libraries(ros_adapter
        PUBLIC
            rclcpp::rclcpp
            ${std_msgs_TARGETS}
            ${sensor_msgs_TARGETS}
            ${geometry_msgs_TARGETS}
            ${nav_msgs_TARGETS}
    )
else()
    add_library(ros_adapter
        src/ros1_impl.cpp
    )
    target_compile_definitions(ros_adapter PUBLIC MR_SLAM_ROS1)
    target_link_libraries(ros_adapter
        PUBLIC
            ${roscpp_LIBRARIES}
            ${std_msgs_LIBRARIES}
            ${sensor_msgs_LIBRARIES}
            ${geometry_msgs_LIBRARIES}
            ${nav_msgs_LIBRARIES}
    )
    target_include_directories(ros_adapter
        PUBLIC
            ${roscpp_INCLUDE_DIRS}
            ${std_msgs_INCLUDE_DIRS}
            ${sensor_msgs_INCLUDE_DIRS}
            ${geometry_msgs_INCLUDE_DIRS}
            ${nav_msgs_INCLUDE_DIRS}
    )
endif()

target_include_directories(ros_adapter
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)

target_link_libraries(ros_adapter
    PUBLIC
        mr_slam::platform_adapter
        Eigen3::Eigen
)

# Export
add_library(mr_slam::ros_adapter ALIAS ros_adapter)
