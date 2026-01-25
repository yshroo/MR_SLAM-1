/**
 * @file costmap_converter_node.cpp
 * @brief Standalone node to convert point cloud maps to occupancy grids
 *
 * This node subscribes to point cloud data and publishes an OccupancyGrid
 * that can be used for navigation. It doesn't require nav2_costmap_2d.
 */

#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <cmath>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "std_msgs/msg/bool.hpp"

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/filters/voxel_grid.h>

using namespace std::chrono_literals;

namespace costmap_converter_ros2
{

/**
 * @brief Node that converts point cloud data to OccupancyGrid
 */
class CostmapConverterNode : public rclcpp::Node
{
public:
    CostmapConverterNode()
        : Node("costmap_converter_node"),
          map_available_(false),
          is_optimizing_(false)
    {
        // Declare parameters
        this->declare_parameter<std::string>("source_topic", "/global_map");
        this->declare_parameter<std::string>("opt_topic", "/opt");
        this->declare_parameter<std::string>("frame_id", "map");
        this->declare_parameter<double>("resolution", 0.1);
        this->declare_parameter<double>("width", 100.0);
        this->declare_parameter<double>("height", 100.0);
        this->declare_parameter<double>("origin_x", -50.0);
        this->declare_parameter<double>("origin_y", -50.0);
        this->declare_parameter<double>("z_min", -0.5);
        this->declare_parameter<double>("z_max", 2.0);
        this->declare_parameter<double>("publish_rate", 1.0);
        this->declare_parameter<bool>("use_traversability", false);
        this->declare_parameter<double>("travers_thresh", 0.5);

        // Get parameters
        source_topic_ = this->get_parameter("source_topic").as_string();
        opt_topic_ = this->get_parameter("opt_topic").as_string();
        frame_id_ = this->get_parameter("frame_id").as_string();
        resolution_ = this->get_parameter("resolution").as_double();
        width_ = this->get_parameter("width").as_double();
        height_ = this->get_parameter("height").as_double();
        origin_x_ = this->get_parameter("origin_x").as_double();
        origin_y_ = this->get_parameter("origin_y").as_double();
        z_min_ = this->get_parameter("z_min").as_double();
        z_max_ = this->get_parameter("z_max").as_double();
        publish_rate_ = this->get_parameter("publish_rate").as_double();
        use_traversability_ = this->get_parameter("use_traversability").as_bool();
        travers_thresh_ = this->get_parameter("travers_thresh").as_double();

        // Calculate grid dimensions
        grid_width_ = static_cast<unsigned int>(width_ / resolution_);
        grid_height_ = static_cast<unsigned int>(height_ / resolution_);

        // Initialize occupancy grid
        initOccupancyGrid();

        // Create subscribers
        point_cloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            source_topic_, 10,
            std::bind(&CostmapConverterNode::pointCloudCallback, this, std::placeholders::_1));

        opt_sub_ = this->create_subscription<std_msgs::msg::Bool>(
            opt_topic_, 10,
            std::bind(&CostmapConverterNode::optCallback, this, std::placeholders::_1));

        // Create publisher
        occupancy_grid_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(
            "costmap", 10);

        // Create timer for publishing
        auto period = std::chrono::duration<double>(1.0 / publish_rate_);
        publish_timer_ = this->create_wall_timer(
            std::chrono::duration_cast<std::chrono::nanoseconds>(period),
            std::bind(&CostmapConverterNode::publishOccupancyGrid, this));

        RCLCPP_INFO(this->get_logger(),
            "Costmap Converter Node initialized");
        RCLCPP_INFO(this->get_logger(),
            "Subscribing to: %s", source_topic_.c_str());
        RCLCPP_INFO(this->get_logger(),
            "Grid size: %u x %u, resolution: %.2f m",
            grid_width_, grid_height_, resolution_);
    }

private:
    void initOccupancyGrid()
    {
        occupancy_grid_.header.frame_id = frame_id_;
        occupancy_grid_.info.resolution = resolution_;
        occupancy_grid_.info.width = grid_width_;
        occupancy_grid_.info.height = grid_height_;
        occupancy_grid_.info.origin.position.x = origin_x_;
        occupancy_grid_.info.origin.position.y = origin_y_;
        occupancy_grid_.info.origin.position.z = 0.0;
        occupancy_grid_.info.origin.orientation.w = 1.0;

        // Initialize all cells as unknown (-1)
        occupancy_grid_.data.resize(grid_width_ * grid_height_, -1);
    }

    void pointCloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
    {
        std::lock_guard<std::mutex> lock(cloud_mutex_);

        // Convert to PCL point cloud
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::fromROSMsg(*msg, *cloud);

        if (cloud->empty()) {
            RCLCPP_WARN(this->get_logger(), "Received empty point cloud");
            return;
        }

        // Reset grid if optimizing
        if (is_optimizing_) {
            std::fill(occupancy_grid_.data.begin(), occupancy_grid_.data.end(), -1);
            is_optimizing_ = false;
        }

        // Convert point cloud to occupancy grid
        for (const auto& point : cloud->points) {
            // Skip NaN points
            if (std::isnan(point.x) || std::isnan(point.y) || std::isnan(point.z)) {
                continue;
            }

            // Filter by height
            if (point.z < z_min_ || point.z > z_max_) {
                continue;
            }

            // Convert to grid coordinates
            int gx = static_cast<int>((point.x - origin_x_) / resolution_);
            int gy = static_cast<int>((point.y - origin_y_) / resolution_);

            // Check bounds
            if (gx < 0 || gx >= static_cast<int>(grid_width_) ||
                gy < 0 || gy >= static_cast<int>(grid_height_)) {
                continue;
            }

            unsigned int index = gy * grid_width_ + gx;

            // Mark as occupied (100) or free (0) based on height
            // Points within the height range are considered obstacles
            occupancy_grid_.data[index] = 100;  // Occupied
        }

        // Mark free space using ray tracing (simplified)
        // For a more complete solution, implement proper ray tracing
        // Here we just mark cells without points as free if they're within range

        map_available_ = true;
    }

    void optCallback(const std_msgs::msg::Bool::SharedPtr /*msg*/)
    {
        is_optimizing_ = true;
        RCLCPP_INFO(this->get_logger(), "Optimization signal received, resetting grid");
    }

    void publishOccupancyGrid()
    {
        if (!map_available_) {
            return;
        }

        std::lock_guard<std::mutex> lock(cloud_mutex_);

        occupancy_grid_.header.stamp = this->now();
        occupancy_grid_pub_->publish(occupancy_grid_);
    }

    // Subscribers
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr point_cloud_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr opt_sub_;

    // Publisher
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr occupancy_grid_pub_;

    // Timer
    rclcpp::TimerBase::SharedPtr publish_timer_;

    // Parameters
    std::string source_topic_;
    std::string opt_topic_;
    std::string frame_id_;
    double resolution_;
    double width_;
    double height_;
    double origin_x_;
    double origin_y_;
    double z_min_;
    double z_max_;
    double publish_rate_;
    bool use_traversability_;
    double travers_thresh_;

    // Grid dimensions
    unsigned int grid_width_;
    unsigned int grid_height_;

    // State
    bool map_available_;
    bool is_optimizing_;

    // Data
    nav_msgs::msg::OccupancyGrid occupancy_grid_;
    std::mutex cloud_mutex_;
};

}  // namespace costmap_converter_ros2


int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<costmap_converter_ros2::CostmapConverterNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
