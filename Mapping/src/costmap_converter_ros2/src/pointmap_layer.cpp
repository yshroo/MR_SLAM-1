/**
 * @file pointmap_layer.cpp
 * @brief ROS 2 costmap layer from point cloud map
 */

#include "costmap_converter_ros2/pointmap_layer.hpp"

#include <chrono>
#include <cmath>

#include "pluginlib/class_list_macros.hpp"
#include "nav2_costmap_2d/costmap_math.hpp"

using namespace std::chrono;
using nav2_costmap_2d::LETHAL_OBSTACLE;
using nav2_costmap_2d::FREE_SPACE;
using nav2_costmap_2d::NO_INFORMATION;

namespace costmap_converter_ros2
{

PointMapLayer::PointMapLayer()
    : count_(0),
      thresh_type_(-1),
      is_updated_(false),
      rolling_window_(false),
      is_optimizing_(false),
      travers_thresh_(-10.0),
      z_thresh_(-1000.0)
{
}

PointMapLayer::~PointMapLayer()
{
}

void PointMapLayer::onInitialize()
{
    auto node = node_.lock();
    if (!node) {
        throw std::runtime_error("Failed to lock node");
    }

    // Declare parameters
    declareParameter("source_topic", rclcpp::ParameterValue("/velodyne_points"));
    declareParameter("opt_topic", rclcpp::ParameterValue("/opt"));
    declareParameter("travers_thresh", rclcpp::ParameterValue(-10.0));
    declareParameter("z_thresh", rclcpp::ParameterValue(-1000.0));
    declareParameter("enabled", rclcpp::ParameterValue(true));

    // Get parameters
    node->get_parameter(name_ + ".source_topic", source_topic_);
    node->get_parameter(name_ + ".opt_topic", opt_topic_);
    node->get_parameter(name_ + ".travers_thresh", travers_thresh_);
    node->get_parameter(name_ + ".z_thresh", z_thresh_);
    node->get_parameter(name_ + ".enabled", enabled_);

    // Determine threshold type
    if (travers_thresh_ != -10.0 && z_thresh_ == -1000.0) {
        thresh_type_ = 0;  // Traversability threshold
    } else if (travers_thresh_ == -10.0 && z_thresh_ != -1000.0) {
        thresh_type_ = 1;  // Height threshold
    } else {
        RCLCPP_ERROR(node->get_logger(),
            "Please set a thresh type for costmap to determine obstacles!");
    }

    RCLCPP_INFO(node->get_logger(),
        "Subscribing to pointcloud topic: %s", source_topic_.c_str());

    // Create subscribers
    point_map_sub_ = node->create_subscription<sensor_msgs::msg::PointCloud2>(
        source_topic_, 100,
        std::bind(&PointMapLayer::pointMapCallback, this, std::placeholders::_1));

    map_opt_sub_ = node->create_subscription<std_msgs::msg::Bool>(
        opt_topic_, 100,
        std::bind(&PointMapLayer::optSignalCallback, this, std::placeholders::_1));

    current_ = true;
}

void PointMapLayer::pointMapCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(cloud_mutex_);

    if (!is_updated_) {
        pcl::PCLPointCloud2 pcl_pc;
        pcl_conversions::toPCL(*msg, pcl_pc);

        PointCloudXYZT::Ptr point_cloud(new PointCloudXYZT);
        pcl::fromPCLPointCloud2(pcl_pc, *point_cloud);
        ob_point_cloud_ = *point_cloud;
        is_updated_ = true;
    }
}

void PointMapLayer::optSignalCallback(const std_msgs::msg::Bool::SharedPtr /*msg*/)
{
    is_optimizing_ = true;
}

void PointMapLayer::updateBounds(
    double robot_x, double robot_y, double robot_yaw,
    double* min_x, double* min_y,
    double* max_x, double* max_y)
{
    auto start = system_clock::now();
    auto node = node_.lock();

    std::lock_guard<std::mutex> lock(cloud_mutex_);

    // Reset costmap on first update or when optimizing
    if (count_ == 0 || is_optimizing_) {
        std::memset(costmap_, static_cast<unsigned char>(NO_INFORMATION),
            size_x_ * size_y_ * sizeof(unsigned char));
        if (node) {
            RCLCPP_WARN(node->get_logger(), "memset whole map");
        }
    }
    count_++;

    if (is_updated_) {
        if (rolling_window_) {
            updateOrigin(robot_x - getSizeInMetersX() / 2,
                         robot_y - getSizeInMetersY() / 2);
        }

        if (!enabled_) {
            return;
        }

        *min_x = 1 - size_x_ * resolution_ / 2;
        *min_y = 1 - size_y_ * resolution_ / 2;
        *max_x = size_x_ * resolution_ / 2 - 1;
        *max_y = size_y_ * resolution_ / 2 - 1;

        useExtraBounds(min_x, min_y, max_x, max_y);

        // Iterate all points
        for (size_t i = 0; i < ob_point_cloud_.points.size(); i++) {
            PointXYZT& point = ob_point_cloud_.points[i];

            unsigned int mx, my;
            double px = point.x;
            double py = point.y;

            if (std::isnan(px) || std::isnan(py)) {
                continue;
            }

            if (!worldToMap(px, py, mx, my)) {
                continue;
            }

            unsigned int index = getIndex(mx, my);

            // Update costmap based on threshold type
            if (thresh_type_ == 0) {
                // Traversability threshold
                if (point.z != -10 && point.z != 10 &&
                    point.travers != -10 && point.travers < travers_thresh_) {
                    costmap_[index] = LETHAL_OBSTACLE;
                } else {
                    costmap_[index] = FREE_SPACE;
                }
            } else if (thresh_type_ == 1) {
                // Height threshold
                if (point.z != -10 && point.z != 10 &&
                    point.travers != -10 && point.z > z_thresh_) {
                    costmap_[index] = LETHAL_OBSTACLE;
                } else {
                    costmap_[index] = FREE_SPACE;
                }
            }

            touch(px, py, min_x, min_y, max_x, max_y);
        }

        updateFootprint(robot_x, robot_y, robot_yaw, min_x, min_y, max_x, max_y);
        is_updated_ = false;
    }

    auto end = system_clock::now();
    auto duration = duration_cast<microseconds>(end - start);
    if (node) {
        RCLCPP_INFO(node->get_logger(), "costmap generation: %lfs",
            static_cast<double>(duration.count()) * microseconds::period::num /
            microseconds::period::den);
    }

    is_optimizing_ = false;
}

void PointMapLayer::updateCosts(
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

void PointMapLayer::reset()
{
    std::lock_guard<std::mutex> lock(cloud_mutex_);
    ob_point_cloud_.clear();
    is_updated_ = false;
    count_ = 0;
    std::memset(costmap_, static_cast<unsigned char>(NO_INFORMATION),
        size_x_ * size_y_ * sizeof(unsigned char));
}

}  // namespace costmap_converter_ros2

PLUGINLIB_EXPORT_CLASS(costmap_converter_ros2::PointMapLayer, nav2_costmap_2d::Layer)
