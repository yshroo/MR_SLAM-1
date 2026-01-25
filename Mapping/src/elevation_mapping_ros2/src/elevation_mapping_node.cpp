/**
 * @file elevation_mapping_node.cpp
 * @brief ROS 2 node entry point for elevation mapping
 */

#include <rclcpp/rclcpp.hpp>
#include "elevation_mapping_ros2/ElevationMappingRos2.hpp"

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<elevation_mapping_ros2::ElevationMappingNode>();

    // Use multi-threaded executor for better performance
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();

    rclcpp::shutdown();
    return 0;
}
