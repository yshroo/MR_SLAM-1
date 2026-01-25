/**
 * @file lio_publisher_ros2.cpp
 * @brief ROS 2 port of LIO_Publisher - Keyframe extraction and submap publishing
 *
 * This node subscribes to FAST-LIO odometry and point clouds,
 * extracts keyframes based on traveled distance, and publishes
 * submaps for the global manager.
 */

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/bool.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>

#include <tf2_ros/transform_broadcaster.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/common/transforms.h>
#include <pcl_conversions/pcl_conversions.h>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "dislam_msgs_ros2/msg/sub_map.hpp"

#include <string>
#include <memory>
#include <cmath>

namespace fast_lio_ros2
{

class LIOPublisherNode : public rclcpp::Node
{
public:
    explicit LIOPublisherNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
        : Node("lio_publisher_node", options),
          is_first_odom_(true),
          signal_num_(0),
          signal_(false),
          distance_(0.0f),
          x0_(0.0f), y0_(0.0f), z0_(0.0f),
          x1_(0.0f), y1_(0.0f), z1_(0.0f)
    {
        // Declare parameters
        this->declare_parameter<double>("dis_th", 1.0);
        this->declare_parameter<std::string>("namespace", "");
        this->declare_parameter<std::string>("robot_id", "0");
        this->declare_parameter<std::string>("sensor_name", "velodyne");
        this->declare_parameter<double>("voxel_size", 0.2);

        // Get parameters
        dis_th_ = this->get_parameter("dis_th").as_double();
        namespace_ = this->get_parameter("namespace").as_string();
        robot_id_ = this->get_parameter("robot_id").as_string();
        sensor_name_ = this->get_parameter("sensor_name").as_string();
        voxel_size_ = this->get_parameter("voxel_size").as_double();

        RCLCPP_INFO(this->get_logger(), "Distance threshold: %.2f m", dis_th_);
        RCLCPP_INFO(this->get_logger(), "Namespace: %s", namespace_.c_str());

        // Format names
        reformatNames();

        // Initialize point cloud
        registered_cloud_.reset(new pcl::PointCloud<pcl::PointXYZI>);

        // Create TF broadcaster
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

        // Create subscribers
        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            namespace_ + "/Odometry", 10,
            std::bind(&LIOPublisherNode::odomCallback, this, std::placeholders::_1));

        cloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            namespace_ + "/cloud_registered", 10,
            std::bind(&LIOPublisherNode::cloudCallback, this, std::placeholders::_1));

        // Create publishers
        cloud_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
            namespace_ + "/merged_cloud_registered", 10);
        signal_pub_ = this->create_publisher<std_msgs::msg::Bool>(
            namespace_ + "/new_keyframe", 10);
        submap_pub_ = this->create_publisher<dislam_msgs_ros2::msg::SubMap>(
            namespace_ + "/submap", 10);

        RCLCPP_INFO(this->get_logger(), "LIO Publisher ROS 2 initialized");
    }

    ~LIOPublisherNode()
    {
        RCLCPP_INFO(this->get_logger(), "LIO Publisher shutting down");
    }

private:
    void reformatNames()
    {
        // Ensure namespace starts with /
        if (!namespace_.empty() && namespace_[0] != '/') {
            namespace_ = "/" + namespace_;
        }
        // Ensure sensor_name starts with /
        if (!sensor_name_.empty() && sensor_name_[0] != '/') {
            sensor_name_ = "/" + sensor_name_;
        }
    }

    void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        if (is_first_odom_) {
            x0_ = msg->pose.pose.position.x;
            y0_ = msg->pose.pose.position.y;
            z0_ = msg->pose.pose.position.z;
            is_first_odom_ = false;
        }

        x1_ = msg->pose.pose.position.x;
        y1_ = msg->pose.pose.position.y;
        z1_ = msg->pose.pose.position.z;

        // Compute distance
        distance_ = std::sqrt(
            std::pow(x1_ - x0_, 2) +
            std::pow(y1_ - y0_, 2) +
            std::pow(z1_ - z0_, 2));

        // Publish TF
        publishTF(*msg);

        // Check if keyframe threshold reached
        if (distance_ > dis_th_) {
            // Update start point
            x0_ = x1_;
            y0_ = y1_;
            z0_ = z1_;

            signal_num_++;
            signal_ = true;
            publishSignal();
            signal_ = false;
            distance_ = 0.0f;

            // Transform cloud to body frame
            pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_body(
                new pcl::PointCloud<pcl::PointXYZI>);

            Eigen::Isometry3d transform = odomToIsometry(*msg);
            Eigen::Matrix4f transform_inv = transform.inverse().matrix().cast<float>();
            pcl::transformPointCloud(*registered_cloud_, *cloud_body, transform_inv);

            // Voxel filter
            pcl::VoxelGrid<pcl::PointXYZI> voxel;
            voxel.setInputCloud(cloud_body);
            voxel.setLeafSize(voxel_size_, voxel_size_, voxel_size_);
            voxel.filter(*cloud_body);

            // Convert to ROS message
            sensor_msgs::msg::PointCloud2 output;
            pcl::toROSMsg(*cloud_body, output);
            output.header.stamp = msg->header.stamp;
            output.header.frame_id = namespace_ + sensor_name_;

            // Publish SubMap
            dislam_msgs_ros2::msg::SubMap submap_msg;
            submap_msg.keyframe_pc = output;
            submap_msg.pose.position.x = msg->pose.pose.position.x;
            submap_msg.pose.position.y = msg->pose.pose.position.y;
            submap_msg.pose.position.z = msg->pose.pose.position.z;
            submap_msg.pose.orientation.x = msg->pose.pose.orientation.x;
            submap_msg.pose.orientation.y = msg->pose.pose.orientation.y;
            submap_msg.pose.orientation.z = msg->pose.pose.orientation.z;
            submap_msg.pose.orientation.w = msg->pose.pose.orientation.w;

            submap_pub_->publish(submap_msg);
            cloud_pub_->publish(output);

            RCLCPP_INFO(this->get_logger(), "Keyframe %d published (%zu points)",
                signal_num_, cloud_body->size());

            // Reset accumulated cloud
            registered_cloud_.reset(new pcl::PointCloud<pcl::PointXYZI>);
        }
    }

    void cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
    {
        pcl::PointCloud<pcl::PointXYZI>::Ptr local_cloud(
            new pcl::PointCloud<pcl::PointXYZI>);
        pcl::fromROSMsg(*msg, *local_cloud);

        // Voxel filter for accumulation
        pcl::VoxelGrid<pcl::PointXYZI> voxel;
        voxel.setInputCloud(local_cloud);
        voxel.setLeafSize(voxel_size_, voxel_size_, voxel_size_);
        voxel.filter(*local_cloud);

        // Accumulate
        *registered_cloud_ += *local_cloud;
    }

    void publishSignal()
    {
        std_msgs::msg::Bool signal_msg;
        signal_msg.data = signal_;
        signal_pub_->publish(signal_msg);
    }

    void publishTF(const nav_msgs::msg::Odometry& msg)
    {
        geometry_msgs::msg::TransformStamped transform;
        transform.header.stamp = msg.header.stamp;
        transform.header.frame_id = namespace_ + "/odom";
        transform.child_frame_id = namespace_ + sensor_name_;

        transform.transform.translation.x = msg.pose.pose.position.x;
        transform.transform.translation.y = msg.pose.pose.position.y;
        transform.transform.translation.z = msg.pose.pose.position.z;
        transform.transform.rotation = msg.pose.pose.orientation;

        tf_broadcaster_->sendTransform(transform);
    }

    Eigen::Isometry3d odomToIsometry(const nav_msgs::msg::Odometry& msg)
    {
        const auto& orientation = msg.pose.pose.orientation;
        const auto& position = msg.pose.pose.position;

        Eigen::Quaterniond quat(
            orientation.w, orientation.x, orientation.y, orientation.z);

        Eigen::Isometry3d isometry = Eigen::Isometry3d::Identity();
        isometry.linear() = quat.toRotationMatrix();
        isometry.translation() = Eigen::Vector3d(position.x, position.y, position.z);

        return isometry;
    }

    // Parameters
    double dis_th_;
    std::string namespace_;
    std::string robot_id_;
    std::string sensor_name_;
    double voxel_size_;

    // State
    bool is_first_odom_;
    int signal_num_;
    bool signal_;
    float distance_;
    float x0_, y0_, z0_;
    float x1_, y1_, z1_;

    // Point cloud accumulator
    pcl::PointCloud<pcl::PointXYZI>::Ptr registered_cloud_;

    // TF
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

    // Subscribers
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;

    // Publishers
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr signal_pub_;
    rclcpp::Publisher<dislam_msgs_ros2::msg::SubMap>::SharedPtr submap_pub_;
};

}  // namespace fast_lio_ros2

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<fast_lio_ros2::LIOPublisherNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
