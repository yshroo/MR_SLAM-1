/**
 * @file elevationmap_layer.cpp
 * @brief ROS 2 costmap layer from elevation/occupancy data
 */

#include "costmap_converter_ros2/elevationmap_layer.hpp"

#include "pluginlib/class_list_macros.hpp"
#include "nav2_costmap_2d/costmap_math.hpp"

using nav2_costmap_2d::LETHAL_OBSTACLE;
using nav2_costmap_2d::FREE_SPACE;
using nav2_costmap_2d::NO_INFORMATION;

namespace costmap_converter_ros2
{

ElevationMapLayer::ElevationMapLayer()
    : travers_thresh_(0.5),
      occupied_thresh_(65),
      free_thresh_(25),
      map_available_(false),
      rolling_window_(false)
{
}

ElevationMapLayer::~ElevationMapLayer()
{
}

void ElevationMapLayer::onInitialize()
{
    auto node = node_.lock();
    if (!node) {
        throw std::runtime_error("Failed to lock node");
    }

    // Declare parameters
    declareParameter("source_topic", rclcpp::ParameterValue("/elevation_map"));
    declareParameter("travers_thresh", rclcpp::ParameterValue(0.5));
    declareParameter("occupied_thresh", rclcpp::ParameterValue(65));
    declareParameter("free_thresh", rclcpp::ParameterValue(25));
    declareParameter("enabled", rclcpp::ParameterValue(true));

    // Get parameters
    node->get_parameter(name_ + ".source_topic", source_topic_);
    node->get_parameter(name_ + ".travers_thresh", travers_thresh_);
    node->get_parameter(name_ + ".occupied_thresh", occupied_thresh_);
    node->get_parameter(name_ + ".free_thresh", free_thresh_);
    node->get_parameter(name_ + ".enabled", enabled_);

    RCLCPP_INFO(node->get_logger(),
        "Subscribing to elevation map topic: %s", source_topic_.c_str());

    // Create subscriber
    elevation_map_sub_ = node->create_subscription<nav_msgs::msg::OccupancyGrid>(
        source_topic_, 10,
        std::bind(&ElevationMapLayer::occupancyGridCallback, this, std::placeholders::_1));

    current_ = true;
}

void ElevationMapLayer::occupancyGridCallback(
    const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(map_mutex_);
    latest_map_ = msg;
    map_available_ = true;
}

void ElevationMapLayer::updateBounds(
    double robot_x, double robot_y, double robot_yaw,
    double* min_x, double* min_y,
    double* max_x, double* max_y)
{
    auto node = node_.lock();

    std::lock_guard<std::mutex> lock(map_mutex_);

    if (rolling_window_) {
        updateOrigin(robot_x - getSizeInMetersX() / 2,
                     robot_y - getSizeInMetersY() / 2);
    }

    if (!enabled_) {
        return;
    }

    useExtraBounds(min_x, min_y, max_x, max_y);

    current_ = map_available_;

    if (map_available_ && latest_map_) {
        double map_origin_x = latest_map_->info.origin.position.x;
        double map_origin_y = latest_map_->info.origin.position.y;
        double map_resolution = latest_map_->info.resolution;
        unsigned int map_width = latest_map_->info.width;
        unsigned int map_height = latest_map_->info.height;

        // Iterate through the occupancy grid
        for (unsigned int j = 0; j < map_height; j++) {
            for (unsigned int i = 0; i < map_width; i++) {
                unsigned int map_index = j * map_width + i;
                int8_t value = latest_map_->data[map_index];

                // Calculate world position
                double px = map_origin_x + (i + 0.5) * map_resolution;
                double py = map_origin_y + (j + 0.5) * map_resolution;

                // Convert to costmap coordinates
                unsigned int mx, my;
                if (!worldToMap(px, py, mx, my)) {
                    continue;
                }

                unsigned int index = getIndex(mx, my);

                // Convert occupancy value to costmap cost
                if (value == -1) {
                    // Unknown
                    costmap_[index] = NO_INFORMATION;
                } else if (value >= occupied_thresh_) {
                    // Occupied (obstacle)
                    costmap_[index] = LETHAL_OBSTACLE;
                } else if (value <= free_thresh_) {
                    // Free space
                    costmap_[index] = FREE_SPACE;
                } else {
                    // Uncertain - treat as free for now
                    costmap_[index] = FREE_SPACE;
                }

                touch(px, py, min_x, min_y, max_x, max_y);
            }
        }

        map_available_ = false;
    }

    updateFootprint(robot_x, robot_y, robot_yaw, min_x, min_y, max_x, max_y);
}

void ElevationMapLayer::updateCosts(
    nav2_costmap_2d::Costmap2D& master_grid,
    int min_i, int min_j,
    int max_i, int max_j)
{
    for (int j = min_j; j < max_j; j++) {
        for (int i = min_i; i < max_i; i++) {
            int index = getIndex(i, j);
            if (costmap_[index] == NO_INFORMATION) {
                continue;
            }
            master_grid.setCost(i, j, costmap_[index]);
        }
    }
}

void ElevationMapLayer::reset()
{
    std::lock_guard<std::mutex> lock(map_mutex_);
    latest_map_.reset();
    map_available_ = false;
    std::memset(costmap_, static_cast<unsigned char>(NO_INFORMATION),
        size_x_ * size_y_ * sizeof(unsigned char));
}

}  // namespace costmap_converter_ros2

PLUGINLIB_EXPORT_CLASS(costmap_converter_ros2::ElevationMapLayer, nav2_costmap_2d::Layer)
