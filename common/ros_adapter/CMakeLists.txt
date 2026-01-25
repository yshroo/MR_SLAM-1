# ROS Adapter Library
# Provides abstraction layer for ROS 1/ROS 2 compatibility

# Check for ROS
if(USE_ROS2)
    find_package(rclcpp QUIET)
    find_package(std_msgs QUIET)
    find_package(sensor_msgs QUIET)
    find_package(geometry_msgs QUIET)
    find_package(nav_msgs QUIET)
    find_package(tf2_ros QUIET)
    find_package(tf2_eigen QUIET)
    find_package(pcl_conversions QUIET)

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
    find_package(tf QUIET)
    find_package(pcl_ros QUIET)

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
            tf2_ros::tf2_ros
            tf2_eigen::tf2_eigen
    )
    if(pcl_conversions_FOUND)
        target_link_libraries(ros_adapter PUBLIC ${pcl_conversions_TARGETS})
    endif()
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
            ${tf_LIBRARIES}
    )
    if(pcl_ros_FOUND)
        target_link_libraries(ros_adapter PUBLIC ${pcl_ros_LIBRARIES})
    endif()
    target_include_directories(ros_adapter
        PUBLIC
            ${roscpp_INCLUDE_DIRS}
            ${std_msgs_INCLUDE_DIRS}
            ${sensor_msgs_INCLUDE_DIRS}
            ${geometry_msgs_INCLUDE_DIRS}
            ${nav_msgs_INCLUDE_DIRS}
            ${tf_INCLUDE_DIRS}
    )
    if(pcl_ros_FOUND)
        target_include_directories(ros_adapter PUBLIC ${pcl_ros_INCLUDE_DIRS})
    endif()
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
