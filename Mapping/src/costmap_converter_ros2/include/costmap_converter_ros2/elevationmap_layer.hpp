/**
 * @file elevationmap_layer.hpp
 * @brief ROS 2 costmap layer from elevation/occupancy data
 */

#ifndef COSTMAP_CONVERTER_ROS2__ELEVATIONMAP_LAYER_HPP_
#define COSTMAP_CONVERTER_ROS2__ELEVATIONMAP_LAYER_HPP_

#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "nav2_costmap_2d/costmap_layer.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

namespace costmap_converter_ros2
{

/**
 * @brief Costmap layer that creates obstacle costs from elevation/traversability data
 *
 * This is a simplified version that works with OccupancyGrid messages.
 * For full grid_map support, grid_map_ros2 would need to be integrated.
 */
class ElevationMapLayer : public nav2_costmap_2d::CostmapLayer
{
public:
    ElevationMapLayer();
    virtual ~ElevationMapLayer();

    /**
     * @brief Initialize the layer
     */
    virtual void onInitialize() override;

    /**
     * @brief Update the bounds of the costmap that need to be updated
     */
    virtual void updateBounds(
        double robot_x, double robot_y, double robot_yaw,
        double* min_x, double* min_y,
        double* max_x, double* max_y) override;

    /**
     * @brief Update the costs in the master costmap
     */
    virtual void updateCosts(
        nav2_costmap_2d::Costmap2D& master_grid,
        int min_i, int min_j,
        int max_i, int max_j) override;

    /**
     * @brief Reset the layer
     */
    virtual void reset() override;

    /**
     * @brief Check if the layer is clearable
     */
    virtual bool isClearable() override { return true; }

private:
    /**
     * @brief Occupancy grid callback
     */
    void occupancyGridCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);

    // Subscribers
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr elevation_map_sub_;

    // Parameters
    std::string source_topic_;
    double travers_thresh_;
    int occupied_thresh_;
    int free_thresh_;

    // State
    bool map_available_;
    bool rolling_window_;

    // Map data
    nav_msgs::msg::OccupancyGrid::SharedPtr latest_map_;
    std::mutex map_mutex_;
};

}  // namespace costmap_converter_ros2

#endif  // COSTMAP_CONVERTER_ROS2__ELEVATIONMAP_LAYER_HPP_
