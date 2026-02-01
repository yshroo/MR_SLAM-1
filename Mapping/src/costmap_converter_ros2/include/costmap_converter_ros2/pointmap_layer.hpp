/**
 * @file pointmap_layer.hpp
 * @brief ROS 2 costmap layer from point cloud map
 */

#ifndef COSTMAP_CONVERTER_ROS2__POINTMAP_LAYER_HPP_
#define COSTMAP_CONVERTER_ROS2__POINTMAP_LAYER_HPP_

#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "nav2_costmap_2d/costmap_layer.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "std_msgs/msg/bool.hpp"

#include <pcl/point_cloud.h>
#include <pcl_conversions/pcl_conversions.h>

#include "costmap_converter_ros2/point_xyzt.hpp"

namespace costmap_converter_ros2
{

/**
 * @brief Costmap layer that creates obstacle costs from point cloud map data
 *
 * This layer subscribes to a point cloud topic and marks cells as obstacles
 * based on traversability or height thresholds.
 */
class PointMapLayer : public nav2_costmap_2d::CostmapLayer
{
public:
    PointMapLayer();
    virtual ~PointMapLayer();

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
     * @brief Point cloud callback
     */
    void pointMapCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);

    /**
     * @brief Optimization signal callback
     */
    void optSignalCallback(const std_msgs::msg::Bool::SharedPtr msg);

    // Subscribers
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr point_map_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr map_opt_sub_;

    // Parameters
    std::string source_topic_;
    std::string opt_topic_;
    double travers_thresh_;
    double z_thresh_;
    int thresh_type_;

    // State
    int count_;
    bool is_updated_;
    bool is_optimizing_;
    bool rolling_window_;

    // Point cloud data
    PointCloudXYZT ob_point_cloud_;
    std::mutex cloud_mutex_;
};

}  // namespace costmap_converter_ros2

#endif  // COSTMAP_CONVERTER_ROS2__POINTMAP_LAYER_HPP_
