/**
 * @file ElevationMappingRos2.hpp
 * @brief ROS 2 port of ElevationMapping for 2.5D terrain mapping
 */

#pragma once

#include <memory>
#include <string>
#include <vector>
#include <mutex>
#include <thread>
#include <unordered_map>
#include <fstream>

// ROS 2
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <std_msgs/msg/bool.hpp>
#include <visualization_msgs/msg/marker.hpp>

// TF2
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_eigen/tf2_eigen.hpp>

// Message filters
#include <message_filters/subscriber.h>
#include <message_filters/cache.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>

// PCL
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/passthrough.h>
#include <pcl/common/transforms.h>
#include <pcl_conversions/pcl_conversions.h>

// Eigen
#include <Eigen/Core>
#include <Eigen/Geometry>

// OpenCV
#include <opencv2/core.hpp>

// Custom messages
#include "dislam_msgs_ros2/msg/sub_map.hpp"
#include "dislam_msgs_ros2/srv/get_init_map.hpp"

#ifdef USE_GRID_MAP
#include <grid_map_core/GridMap.hpp>
#include <grid_map_ros/GridMapRosConverter.hpp>
#include <grid_map_msgs/msg/grid_map.hpp>
#endif

namespace elevation_mapping_ros2
{

// Point type definitions
struct EIGEN_ALIGN16 PointXYZRGBT
{
    PCL_ADD_POINT4D;
    PCL_ADD_RGB;
    float traversability;
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

using PointCloud = pcl::PointCloud<pcl::PointXYZRGB>;
using PointCloudPtr = PointCloud::Ptr;

/**
 * @brief Grid point for hash map storage
 */
struct GridPoint
{
    int x;
    int y;

    bool operator==(const GridPoint& other) const
    {
        return x == other.x && y == other.y;
    }
};

struct GridPointHash
{
    std::size_t operator()(const GridPoint& p) const
    {
        return std::hash<int>()(p.x) ^ (std::hash<int>()(p.y) << 1);
    }
};

struct GridPointData
{
    float z;
    float variance;
    uint8_t r, g, b;
    float traversability;
    int count;
};

using LocalMap = std::unordered_map<GridPoint, GridPointData, GridPointHash>;

/**
 * @brief Main elevation mapping class for ROS 2
 */
class ElevationMappingNode : public rclcpp::Node
{
public:
    using SyncPolicy = message_filters::sync_policies::ApproximateTime<
        sensor_msgs::msg::PointCloud2,
        sensor_msgs::msg::Image>;

    /**
     * @brief Constructor
     * @param options Node options
     */
    explicit ElevationMappingNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

    /**
     * @brief Destructor
     */
    virtual ~ElevationMappingNode();

private:
    /**
     * @brief Read and validate parameters
     */
    bool readParameters();

    /**
     * @brief Initialize publishers, subscribers, and services
     */
    bool initialize();

    /**
     * @brief Point cloud callback (without image synchronization)
     */
    void pointCloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& msg);

    /**
     * @brief Synchronized callback for point cloud and image
     */
    void syncCallback(
        const sensor_msgs::msg::PointCloud2::ConstSharedPtr& cloud_msg,
        const sensor_msgs::msg::Image::ConstSharedPtr& image_msg);

    /**
     * @brief New keyframe signal callback
     */
    void keyframeSignalCallback(const std_msgs::msg::Bool::ConstSharedPtr& msg);

    /**
     * @brief Map saving signal callback
     */
    void savingSignalCallback(const std_msgs::msg::Bool::ConstSharedPtr& msg);

    /**
     * @brief Optimized keyframe callback
     */
    void optKeyframeCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& msg);

    /**
     * @brief Service callback for getting initial map
     */
    void getInitMapService(
        const std::shared_ptr<dislam_msgs_ros2::srv::GetInitMap::Request> request,
        std::shared_ptr<dislam_msgs_ros2::srv::GetInitMap::Response> response);

    /**
     * @brief Update the local elevation map with new point cloud data
     */
    void updateLocalMap(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& cloud_msg);

    /**
     * @brief Update map location to follow the robot
     */
    bool updateMapLocation();

    /**
     * @brief Publish visualization data
     */
    void publishVisualization();

    /**
     * @brief Timer callback for periodic map publishing
     */
    void publishTimerCallback();

    /**
     * @brief Convert local hash map to point cloud
     */
    void localMapToPointCloud(const LocalMap& local_map, PointCloudPtr& cloud);

    /**
     * @brief Convert point cloud to local hash map
     */
    void pointCloudToLocalMap(const PointCloud& cloud, LocalMap& local_map);

    /**
     * @brief Save map to file
     */
    void saveMap();

    // Parameters
    std::string robot_name_;
    std::string robot_id_;
    std::string map_frame_id_;
    std::string base_frame_id_;
    std::string sensor_frame_id_;
    std::string track_point_frame_id_;
    std::string point_cloud_topic_;
    std::string image_topic_;

    double resolution_;
    double local_map_size_;
    double min_height_;
    double max_height_;
    double traversability_threshold_;
    int robot_pose_cache_size_;
    bool use_image_sync_;

    // TF
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    // Subscribers
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr point_cloud_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr keyframe_signal_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr saving_signal_sub_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr opt_keyframe_sub_;

    // Message filter subscribers (for sync)
    std::shared_ptr<message_filters::Subscriber<sensor_msgs::msg::PointCloud2>> sync_cloud_sub_;
    std::shared_ptr<message_filters::Subscriber<sensor_msgs::msg::Image>> sync_image_sub_;
    std::shared_ptr<message_filters::Synchronizer<SyncPolicy>> synchronizer_;

    // Publishers
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr local_map_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr global_map_pub_;
    rclcpp::Publisher<dislam_msgs_ros2::msg::SubMap>::SharedPtr submap_pub_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr occupancy_grid_pub_;

#ifdef USE_GRID_MAP
    rclcpp::Publisher<grid_map_msgs::msg::GridMap>::SharedPtr grid_map_pub_;
#endif

    // Services
    rclcpp::Service<dislam_msgs_ros2::srv::GetInitMap>::SharedPtr get_init_map_service_;

    // Timer
    rclcpp::TimerBase::SharedPtr publish_timer_;

    // Map data
    LocalMap local_map_;
    std::vector<PointCloudPtr> global_map_clouds_;
    std::vector<Eigen::Isometry3d> global_map_poses_;

#ifdef USE_GRID_MAP
    std::shared_ptr<grid_map::GridMap> grid_map_;
#endif

    // State
    bool initialized_;
    bool new_keyframe_;
    int keyframe_count_;
    Eigen::Vector3d current_position_;
    Eigen::Vector3d track_point_;

    // Mutex
    std::mutex local_map_mutex_;
    std::mutex global_map_mutex_;

    // Timing
    rclcpp::Time last_update_time_;
};

}  // namespace elevation_mapping_ros2

// Register point type with PCL
POINT_CLOUD_REGISTER_POINT_STRUCT(elevation_mapping_ros2::PointXYZRGBT,
    (float, x, x)
    (float, y, y)
    (float, z, z)
    (float, rgb, rgb)
    (float, traversability, traversability)
)
