/**
 * @file ElevationMappingRos2.cpp
 * @brief Implementation of ROS 2 elevation mapping node
 */

#include "elevation_mapping_ros2/ElevationMappingRos2.hpp"

#include <pcl/io/pcd_io.h>
#include <pcl/filters/statistical_outlier_removal.h>

using namespace std::chrono_literals;
using std::placeholders::_1;
using std::placeholders::_2;

namespace elevation_mapping_ros2
{

ElevationMappingNode::ElevationMappingNode(const rclcpp::NodeOptions& options)
    : Node("elevation_mapping_node", options),
      initialized_(false),
      new_keyframe_(false),
      keyframe_count_(0),
      current_position_(Eigen::Vector3d::Zero()),
      track_point_(Eigen::Vector3d::Zero())
{
    RCLCPP_INFO(this->get_logger(), "Initializing Elevation Mapping ROS 2 node...");

    if (!readParameters()) {
        RCLCPP_ERROR(this->get_logger(), "Failed to read parameters");
        return;
    }

    if (!initialize()) {
        RCLCPP_ERROR(this->get_logger(), "Failed to initialize node");
        return;
    }

    initialized_ = true;
    last_update_time_ = this->now();

    RCLCPP_INFO(this->get_logger(), "Elevation Mapping ROS 2 node initialized");
    RCLCPP_INFO(this->get_logger(), "Robot: %s, Map frame: %s",
        robot_name_.c_str(), map_frame_id_.c_str());
}

ElevationMappingNode::~ElevationMappingNode()
{
    RCLCPP_INFO(this->get_logger(), "Shutting down Elevation Mapping node");
}

bool ElevationMappingNode::readParameters()
{
    // Declare and get parameters
    this->declare_parameter<std::string>("robot_name", "robot_1");
    this->declare_parameter<std::string>("robot_id", "0");
    this->declare_parameter<std::string>("map_frame_id", "map");
    this->declare_parameter<std::string>("base_frame_id", "base_link");
    this->declare_parameter<std::string>("sensor_frame_id", "velodyne");
    this->declare_parameter<std::string>("track_point_frame_id", "base_link");
    this->declare_parameter<std::string>("point_cloud_topic", "velodyne_points");
    this->declare_parameter<std::string>("image_topic", "camera/image_raw");

    this->declare_parameter<double>("resolution", 0.1);
    this->declare_parameter<double>("local_map_size", 20.0);
    this->declare_parameter<double>("min_height", -1.0);
    this->declare_parameter<double>("max_height", 2.0);
    this->declare_parameter<double>("traversability_threshold", 0.5);
    this->declare_parameter<int>("robot_pose_cache_size", 200);
    this->declare_parameter<bool>("use_image_sync", false);
    this->declare_parameter<double>("publish_rate", 1.0);

    robot_name_ = this->get_parameter("robot_name").as_string();
    robot_id_ = this->get_parameter("robot_id").as_string();
    map_frame_id_ = this->get_parameter("map_frame_id").as_string();
    base_frame_id_ = this->get_parameter("base_frame_id").as_string();
    sensor_frame_id_ = this->get_parameter("sensor_frame_id").as_string();
    track_point_frame_id_ = this->get_parameter("track_point_frame_id").as_string();
    point_cloud_topic_ = this->get_parameter("point_cloud_topic").as_string();
    image_topic_ = this->get_parameter("image_topic").as_string();

    resolution_ = this->get_parameter("resolution").as_double();
    local_map_size_ = this->get_parameter("local_map_size").as_double();
    min_height_ = this->get_parameter("min_height").as_double();
    max_height_ = this->get_parameter("max_height").as_double();
    traversability_threshold_ = this->get_parameter("traversability_threshold").as_double();
    robot_pose_cache_size_ = this->get_parameter("robot_pose_cache_size").as_int();
    use_image_sync_ = this->get_parameter("use_image_sync").as_bool();

    double publish_rate = this->get_parameter("publish_rate").as_double();

    RCLCPP_INFO(this->get_logger(), "Parameters loaded:");
    RCLCPP_INFO(this->get_logger(), "  Robot name: %s", robot_name_.c_str());
    RCLCPP_INFO(this->get_logger(), "  Resolution: %.2f m", resolution_);
    RCLCPP_INFO(this->get_logger(), "  Local map size: %.1f m", local_map_size_);
    RCLCPP_INFO(this->get_logger(), "  Height range: [%.1f, %.1f] m", min_height_, max_height_);

    return true;
}

bool ElevationMappingNode::initialize()
{
    // Initialize TF
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // Create publishers
    local_map_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
        "elevation_map/local", 10);
    global_map_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
        "elevation_map/global", 10);
    submap_pub_ = this->create_publisher<dislam_msgs_ros2::msg::SubMap>(
        "submap", 10);
    occupancy_grid_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(
        "elevation_map/occupancy", 10);

#ifdef USE_GRID_MAP
    grid_map_pub_ = this->create_publisher<grid_map_msgs::msg::GridMap>(
        "elevation_map/grid_map", 10);

    // Initialize grid map
    grid_map_ = std::make_shared<grid_map::GridMap>(
        std::vector<std::string>{"elevation", "variance", "traversability"});
    grid_map_->setGeometry(
        grid_map::Length(local_map_size_, local_map_size_),
        resolution_,
        grid_map::Position(0.0, 0.0));
    grid_map_->setFrameId(map_frame_id_);
#endif

    // Create subscribers
    if (use_image_sync_) {
        // Synchronized point cloud and image
        sync_cloud_sub_ = std::make_shared<message_filters::Subscriber<sensor_msgs::msg::PointCloud2>>(
            this, point_cloud_topic_);
        sync_image_sub_ = std::make_shared<message_filters::Subscriber<sensor_msgs::msg::Image>>(
            this, image_topic_);

        synchronizer_ = std::make_shared<message_filters::Synchronizer<SyncPolicy>>(
            SyncPolicy(10), *sync_cloud_sub_, *sync_image_sub_);
        synchronizer_->registerCallback(
            std::bind(&ElevationMappingNode::syncCallback, this, _1, _2));

        RCLCPP_INFO(this->get_logger(), "Using synchronized point cloud and image");
    } else {
        // Point cloud only
        point_cloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            point_cloud_topic_, 10,
            std::bind(&ElevationMappingNode::pointCloudCallback, this, _1));

        RCLCPP_INFO(this->get_logger(), "Subscribed to: %s", point_cloud_topic_.c_str());
    }

    // Signal subscribers
    keyframe_signal_sub_ = this->create_subscription<std_msgs::msg::Bool>(
        "keyframe_signal", 10,
        std::bind(&ElevationMappingNode::keyframeSignalCallback, this, _1));

    saving_signal_sub_ = this->create_subscription<std_msgs::msg::Bool>(
        "save_map_signal", 10,
        std::bind(&ElevationMappingNode::savingSignalCallback, this, _1));

    opt_keyframe_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        "opt_keyframe", 10,
        std::bind(&ElevationMappingNode::optKeyframeCallback, this, _1));

    // Create service
    get_init_map_service_ = this->create_service<dislam_msgs_ros2::srv::GetInitMap>(
        "get_init_map",
        std::bind(&ElevationMappingNode::getInitMapService, this, _1, _2));

    // Create timer for periodic publishing
    double publish_rate = this->get_parameter("publish_rate").as_double();
    auto period = std::chrono::duration<double>(1.0 / publish_rate);
    publish_timer_ = this->create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(period),
        std::bind(&ElevationMappingNode::publishTimerCallback, this));

    return true;
}

void ElevationMappingNode::pointCloudCallback(
    const sensor_msgs::msg::PointCloud2::ConstSharedPtr& msg)
{
    if (!initialized_) {
        return;
    }

    updateLocalMap(msg);
}

void ElevationMappingNode::syncCallback(
    const sensor_msgs::msg::PointCloud2::ConstSharedPtr& cloud_msg,
    const sensor_msgs::msg::Image::ConstSharedPtr& /*image_msg*/)
{
    if (!initialized_) {
        return;
    }

    // For now, just process the point cloud
    // Image processing can be added later for color mapping
    updateLocalMap(cloud_msg);
}

void ElevationMappingNode::updateLocalMap(
    const sensor_msgs::msg::PointCloud2::ConstSharedPtr& cloud_msg)
{
    // Convert to PCL
    pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZRGB>);
    pcl::fromROSMsg(*cloud_msg, *cloud);

    if (cloud->empty()) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
            "Received empty point cloud");
        return;
    }

    // Get transform from sensor to map frame
    geometry_msgs::msg::TransformStamped transform;
    try {
        transform = tf_buffer_->lookupTransform(
            map_frame_id_,
            cloud_msg->header.frame_id,
            tf2::TimePointZero);
    } catch (const tf2::TransformException& ex) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
            "Could not get transform: %s", ex.what());
        return;
    }

    // Transform point cloud to map frame
    Eigen::Affine3d transform_eigen = tf2::transformToEigen(transform);
    pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud_transformed(
        new pcl::PointCloud<pcl::PointXYZRGB>);
    pcl::transformPointCloud(*cloud, *cloud_transformed, transform_eigen);

    // Update current position
    current_position_ = transform_eigen.translation();

    // Filter by height
    pcl::PassThrough<pcl::PointXYZRGB> pass;
    pass.setInputCloud(cloud_transformed);
    pass.setFilterFieldName("z");
    pass.setFilterLimits(current_position_.z() + min_height_,
                         current_position_.z() + max_height_);
    pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud_filtered(
        new pcl::PointCloud<pcl::PointXYZRGB>);
    pass.filter(*cloud_filtered);

    // Update local map
    {
        std::lock_guard<std::mutex> lock(local_map_mutex_);

        for (const auto& point : cloud_filtered->points) {
            if (std::isnan(point.x) || std::isnan(point.y) || std::isnan(point.z)) {
                continue;
            }

            // Check if point is within local map bounds
            double dx = point.x - current_position_.x();
            double dy = point.y - current_position_.y();
            if (std::abs(dx) > local_map_size_ / 2.0 ||
                std::abs(dy) > local_map_size_ / 2.0) {
                continue;
            }

            // Grid coordinates
            GridPoint grid_point;
            grid_point.x = static_cast<int>(std::floor(point.x / resolution_));
            grid_point.y = static_cast<int>(std::floor(point.y / resolution_));

            // Update or insert
            auto it = local_map_.find(grid_point);
            if (it != local_map_.end()) {
                // Update existing cell with weighted average
                GridPointData& data = it->second;
                float alpha = 1.0f / (data.count + 1);
                data.z = (1.0f - alpha) * data.z + alpha * point.z;
                data.r = static_cast<uint8_t>((1.0f - alpha) * data.r + alpha * point.r);
                data.g = static_cast<uint8_t>((1.0f - alpha) * data.g + alpha * point.g);
                data.b = static_cast<uint8_t>((1.0f - alpha) * data.b + alpha * point.b);
                data.count++;
            } else {
                // Insert new cell
                GridPointData data;
                data.z = point.z;
                data.variance = 0.01f;
                data.r = point.r;
                data.g = point.g;
                data.b = point.b;
                data.traversability = 1.0f;  // Will be computed later
                data.count = 1;
                local_map_[grid_point] = data;
            }
        }
    }

    last_update_time_ = this->now();
}

void ElevationMappingNode::keyframeSignalCallback(
    const std_msgs::msg::Bool::ConstSharedPtr& msg)
{
    if (msg->data) {
        new_keyframe_ = true;
        keyframe_count_++;
        RCLCPP_INFO(this->get_logger(), "New keyframe signal received (count: %d)",
            keyframe_count_);

        // Store current local map as submap
        std::lock_guard<std::mutex> lock(global_map_mutex_);

        PointCloudPtr submap_cloud(new PointCloud);
        localMapToPointCloud(local_map_, submap_cloud);

        if (!submap_cloud->empty()) {
            global_map_clouds_.push_back(submap_cloud);

            Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
            pose.translation() = current_position_;
            global_map_poses_.push_back(pose);

            // Publish submap
            dislam_msgs_ros2::msg::SubMap submap_msg;
            pcl::toROSMsg(*submap_cloud, submap_msg.submap);
            submap_msg.submap.header.stamp = this->now();
            submap_msg.submap.header.frame_id = map_frame_id_;

            // Set pose from current position
            submap_msg.pose.position.x = current_position_.x();
            submap_msg.pose.position.y = current_position_.y();
            submap_msg.pose.position.z = current_position_.z();
            submap_msg.pose.orientation.w = 1.0;

            submap_pub_->publish(submap_msg);
        }
    }
}

void ElevationMappingNode::savingSignalCallback(
    const std_msgs::msg::Bool::ConstSharedPtr& msg)
{
    if (msg->data) {
        RCLCPP_INFO(this->get_logger(), "Map saving signal received");
        saveMap();
    }
}

void ElevationMappingNode::optKeyframeCallback(
    const sensor_msgs::msg::PointCloud2::ConstSharedPtr& /*msg*/)
{
    // Handle optimized keyframe - update global map poses
    RCLCPP_INFO(this->get_logger(), "Optimized keyframe received");
    // Implementation depends on optimization output format
}

void ElevationMappingNode::getInitMapService(
    const std::shared_ptr<dislam_msgs_ros2::srv::GetInitMap::Request> /*request*/,
    std::shared_ptr<dislam_msgs_ros2::srv::GetInitMap::Response> response)
{
    std::lock_guard<std::mutex> lock(local_map_mutex_);

    PointCloudPtr cloud(new PointCloud);
    localMapToPointCloud(local_map_, cloud);

    pcl::toROSMsg(*cloud, response->submap);
    response->submap.header.stamp = this->now();
    response->submap.header.frame_id = map_frame_id_;

    RCLCPP_INFO(this->get_logger(), "GetInitMap service called, returning %zu points",
        cloud->size());
}

void ElevationMappingNode::publishTimerCallback()
{
    publishVisualization();
}

void ElevationMappingNode::publishVisualization()
{
    if (!initialized_) {
        return;
    }

    // Publish local map
    {
        std::lock_guard<std::mutex> lock(local_map_mutex_);

        PointCloudPtr cloud(new PointCloud);
        localMapToPointCloud(local_map_, cloud);

        if (!cloud->empty()) {
            sensor_msgs::msg::PointCloud2 msg;
            pcl::toROSMsg(*cloud, msg);
            msg.header.stamp = this->now();
            msg.header.frame_id = map_frame_id_;
            local_map_pub_->publish(msg);
        }
    }

    // Publish global map (combined submaps)
    {
        std::lock_guard<std::mutex> lock(global_map_mutex_);

        if (!global_map_clouds_.empty()) {
            PointCloudPtr global_cloud(new PointCloud);
            for (const auto& submap : global_map_clouds_) {
                *global_cloud += *submap;
            }

            // Downsample for visualization
            pcl::VoxelGrid<pcl::PointXYZRGB> voxel;
            voxel.setInputCloud(global_cloud);
            voxel.setLeafSize(resolution_ * 2, resolution_ * 2, resolution_ * 2);
            PointCloudPtr global_filtered(new PointCloud);
            voxel.filter(*global_filtered);

            sensor_msgs::msg::PointCloud2 msg;
            pcl::toROSMsg(*global_filtered, msg);
            msg.header.stamp = this->now();
            msg.header.frame_id = map_frame_id_;
            global_map_pub_->publish(msg);
        }
    }

    // Publish occupancy grid
    {
        std::lock_guard<std::mutex> lock(local_map_mutex_);

        if (!local_map_.empty()) {
            nav_msgs::msg::OccupancyGrid occ_msg;
            occ_msg.header.stamp = this->now();
            occ_msg.header.frame_id = map_frame_id_;

            int grid_size = static_cast<int>(local_map_size_ / resolution_);
            occ_msg.info.resolution = resolution_;
            occ_msg.info.width = grid_size;
            occ_msg.info.height = grid_size;
            occ_msg.info.origin.position.x = current_position_.x() - local_map_size_ / 2;
            occ_msg.info.origin.position.y = current_position_.y() - local_map_size_ / 2;
            occ_msg.info.origin.position.z = 0;
            occ_msg.info.origin.orientation.w = 1.0;

            occ_msg.data.resize(grid_size * grid_size, -1);  // Unknown

            int origin_gx = static_cast<int>(std::floor(
                (current_position_.x() - local_map_size_ / 2) / resolution_));
            int origin_gy = static_cast<int>(std::floor(
                (current_position_.y() - local_map_size_ / 2) / resolution_));

            for (const auto& [grid_point, data] : local_map_) {
                int local_x = grid_point.x - origin_gx;
                int local_y = grid_point.y - origin_gy;

                if (local_x >= 0 && local_x < grid_size &&
                    local_y >= 0 && local_y < grid_size) {
                    int index = local_y * grid_size + local_x;

                    // Convert traversability to occupancy (0-100)
                    if (data.traversability < traversability_threshold_) {
                        occ_msg.data[index] = 100;  // Occupied (obstacle)
                    } else {
                        occ_msg.data[index] = 0;    // Free
                    }
                }
            }

            occupancy_grid_pub_->publish(occ_msg);
        }
    }
}

void ElevationMappingNode::localMapToPointCloud(
    const LocalMap& local_map, PointCloudPtr& cloud)
{
    cloud->clear();
    cloud->reserve(local_map.size());

    for (const auto& [grid_point, data] : local_map) {
        pcl::PointXYZRGB point;
        point.x = grid_point.x * resolution_ + resolution_ / 2;
        point.y = grid_point.y * resolution_ + resolution_ / 2;
        point.z = data.z;
        point.r = data.r;
        point.g = data.g;
        point.b = data.b;
        cloud->push_back(point);
    }
}

void ElevationMappingNode::pointCloudToLocalMap(
    const PointCloud& cloud, LocalMap& local_map)
{
    local_map.clear();

    for (const auto& point : cloud.points) {
        GridPoint grid_point;
        grid_point.x = static_cast<int>(std::floor(point.x / resolution_));
        grid_point.y = static_cast<int>(std::floor(point.y / resolution_));

        GridPointData data;
        data.z = point.z;
        data.variance = 0.01f;
        data.r = point.r;
        data.g = point.g;
        data.b = point.b;
        data.traversability = 1.0f;
        data.count = 1;

        local_map[grid_point] = data;
    }
}

void ElevationMappingNode::saveMap()
{
    std::lock_guard<std::mutex> lock(global_map_mutex_);

    // Combine all submaps
    PointCloudPtr combined(new PointCloud);
    for (const auto& submap : global_map_clouds_) {
        *combined += *submap;
    }

    // Add current local map
    {
        std::lock_guard<std::mutex> lock2(local_map_mutex_);
        PointCloudPtr local_cloud(new PointCloud);
        localMapToPointCloud(local_map_, local_cloud);
        *combined += *local_cloud;
    }

    if (combined->empty()) {
        RCLCPP_WARN(this->get_logger(), "No data to save");
        return;
    }

    std::string filename = robot_name_ + "_elevation_map.pcd";
    pcl::io::savePCDFileBinary(filename, *combined);
    RCLCPP_INFO(this->get_logger(), "Saved elevation map to %s (%zu points)",
        filename.c_str(), combined->size());
}

}  // namespace elevation_mapping_ros2
