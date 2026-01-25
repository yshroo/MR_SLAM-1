/**
 * @file global_manager_ros2.cpp
 * @brief ROS 2 port of Global Manager for Multi-robot SLAM
 *
 * This is a simplified skeleton that demonstrates the ROS 2 node structure.
 * The full implementation mirrors the original ROS 1 version.
 */

#include <atomic>
#include <mutex>
#include <thread>
#include <string>
#include <chrono>
#include <memory>
#include <vector>
#include <unordered_map>

// ROS 2
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_eigen/tf2_eigen.hpp>

// PCL
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/registration/icp.h>
#include <pcl/registration/gicp.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/common/transforms.h>
#include <pcl_conversions/pcl_conversions.h>

// Eigen
#include <Eigen/Core>
#include <Eigen/Geometry>

// Boost (for GTSAM compatibility)
#include <boost/make_shared.hpp>

// GTSAM
#include <gtsam/geometry/Pose3.h>
#include <gtsam/slam/PriorFactor.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/inference/Symbol.h>

// Custom messages
#include "dislam_msgs_ros2/msg/sub_map.hpp"
#include "dislam_msgs_ros2/msg/loop.hpp"
#include "dislam_msgs_ros2/msg/loops.hpp"
#include "dislam_msgs_ros2/msg/keyframe_info.hpp"

using namespace std::chrono_literals;
using PointType = pcl::PointXYZI;
using PointCloud = pcl::PointCloud<PointType>;

namespace global_manager_ros2
{

/**
 * @brief Robot handler structure for managing per-robot data
 */
struct RobotHandle
{
    int robot_id;
    bool init_state = false;
    std::string robot_name;
    std::mutex mutex;

    // Point cloud data
    PointCloud::Ptr local_map;
    std::vector<PointCloud::Ptr> submaps;
    std::vector<Eigen::Isometry3d, Eigen::aligned_allocator<Eigen::Isometry3d>> trajectory;

    // GTSAM pose graph
    gtsam::NonlinearFactorGraph::shared_ptr graph;
    gtsam::Values::shared_ptr initial_values;

    // ROS 2 communication
    rclcpp::Subscription<dislam_msgs_ros2::msg::SubMap>::SharedPtr submap_sub;

    RobotHandle() : local_map(new PointCloud()) {}
};

/**
 * @brief GlobalManagerNode - ROS 2 node for multi-robot SLAM coordination
 */
class GlobalManagerNode : public rclcpp::Node
{
public:
    GlobalManagerNode()
        : Node("global_manager_node")
    {
        // Initialize
        initializeParameters();
        initializePublishersSubscribers();
        initializePoseGraph();

        // Start threads
        startThreads();

        RCLCPP_INFO(this->get_logger(), "Global Manager ROS 2 node initialized");
    }

    ~GlobalManagerNode()
    {
        // Stop threads
        running_ = false;
        if (discovery_thread_.joinable()) discovery_thread_.join();
        if (composing_thread_.joinable()) composing_thread_.join();
        if (loop_closing_thread_.joinable()) loop_closing_thread_.join();
        if (tf_publish_thread_.joinable()) tf_publish_thread_.join();
    }

private:
    /*** Parameters ***/
    std::string robot_namespace_;
    std::string global_map_frame_;
    double discovery_rate_ = 1.0;
    double composing_rate_ = 0.5;
    double tf_publish_rate_ = 10.0;
    double loop_detection_rate_ = 1.0;
    double submap_voxel_leaf_size_ = 0.4;
    double icp_fitness_threshold_ = 0.3;
    bool publish_tf_ = true;
    bool loop_closure_enable_ = true;

    /*** Robot management ***/
    std::mutex robots_mutex_;
    std::unordered_map<std::string, std::shared_ptr<RobotHandle>> robots_;
    std::vector<std::string> robot_names_;

    /*** Pose graph ***/
    std::mutex graph_mutex_;
    gtsam::NonlinearFactorGraph::shared_ptr global_graph_;
    gtsam::Values::shared_ptr global_values_;
    gtsam::noiseModel::Diagonal::shared_ptr odometry_noise_;
    gtsam::noiseModel::Diagonal::shared_ptr loop_noise_;

    /*** Map data ***/
    std::mutex map_mutex_;
    PointCloud::Ptr merged_map_;
    std::vector<Eigen::Isometry3d, Eigen::aligned_allocator<Eigen::Isometry3d>> map_transforms_;

    /*** ROS 2 Publishers ***/
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr merged_map_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pose_graph_pub_;

    /*** ROS 2 Subscribers ***/
    rclcpp::Subscription<dislam_msgs_ros2::msg::Loops>::SharedPtr loop_info_sub_;

    /*** TF ***/
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

    /*** Threads ***/
    std::atomic<bool> running_{true};
    std::thread discovery_thread_;
    std::thread composing_thread_;
    std::thread loop_closing_thread_;
    std::thread tf_publish_thread_;

    /*** Filters ***/
    pcl::VoxelGrid<PointType> voxel_filter_;

    /**
     * @brief Initialize parameters from ROS 2 parameter server
     */
    void initializeParameters()
    {
        // Declare parameters
        this->declare_parameter<std::string>("robot_namespace", "");
        this->declare_parameter<std::string>("global_map_frame", "map");
        this->declare_parameter<double>("discovery_rate", 1.0);
        this->declare_parameter<double>("composing_rate", 0.5);
        this->declare_parameter<double>("tf_publish_rate", 10.0);
        this->declare_parameter<double>("loop_detection_rate", 1.0);
        this->declare_parameter<double>("submap_voxel_leaf_size", 0.4);
        this->declare_parameter<double>("icp_fitness_threshold", 0.3);
        this->declare_parameter<bool>("publish_tf", true);
        this->declare_parameter<bool>("loop_closure_enable", true);

        // Get parameters
        robot_namespace_ = this->get_parameter("robot_namespace").as_string();
        global_map_frame_ = this->get_parameter("global_map_frame").as_string();
        discovery_rate_ = this->get_parameter("discovery_rate").as_double();
        composing_rate_ = this->get_parameter("composing_rate").as_double();
        tf_publish_rate_ = this->get_parameter("tf_publish_rate").as_double();
        loop_detection_rate_ = this->get_parameter("loop_detection_rate").as_double();
        submap_voxel_leaf_size_ = this->get_parameter("submap_voxel_leaf_size").as_double();
        icp_fitness_threshold_ = this->get_parameter("icp_fitness_threshold").as_double();
        publish_tf_ = this->get_parameter("publish_tf").as_bool();
        loop_closure_enable_ = this->get_parameter("loop_closure_enable").as_bool();

        // Initialize voxel filter
        voxel_filter_.setLeafSize(submap_voxel_leaf_size_, submap_voxel_leaf_size_, submap_voxel_leaf_size_);

        RCLCPP_INFO(this->get_logger(), "Parameters loaded");
    }

    /**
     * @brief Initialize ROS 2 publishers and subscribers
     */
    void initializePublishersSubscribers()
    {
        // Publishers
        merged_map_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
            "global_map", 10);

        pose_graph_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
            "pose_graph", 10);

        // Subscribers
        loop_info_sub_ = this->create_subscription<dislam_msgs_ros2::msg::Loops>(
            "loop_info", 10,
            std::bind(&GlobalManagerNode::loopInfoCallback, this, std::placeholders::_1));

        // TF broadcaster
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

        RCLCPP_INFO(this->get_logger(), "Publishers and subscribers initialized");
    }

    /**
     * @brief Initialize GTSAM pose graph components
     */
    void initializePoseGraph()
    {
        global_graph_ = boost::make_shared<gtsam::NonlinearFactorGraph>();
        global_values_ = boost::make_shared<gtsam::Values>();
        merged_map_.reset(new PointCloud());

        // Noise models
        gtsam::Vector6 odom_sigmas;
        odom_sigmas << 0.1, 0.1, 0.1, 0.1, 0.1, 0.1;
        odometry_noise_ = gtsam::noiseModel::Diagonal::Sigmas(odom_sigmas);

        gtsam::Vector6 loop_sigmas;
        loop_sigmas << 0.2, 0.2, 0.2, 0.2, 0.2, 0.2;
        loop_noise_ = gtsam::noiseModel::Diagonal::Sigmas(loop_sigmas);

        RCLCPP_INFO(this->get_logger(), "Pose graph initialized");
    }

    /**
     * @brief Start processing threads
     */
    void startThreads()
    {
        discovery_thread_ = std::thread(&GlobalManagerNode::discoveryThread, this);
        composing_thread_ = std::thread(&GlobalManagerNode::mapComposingThread, this);
        tf_publish_thread_ = std::thread(&GlobalManagerNode::tfPublishThread, this);

        if (loop_closure_enable_)
        {
            loop_closing_thread_ = std::thread(&GlobalManagerNode::loopClosingThread, this);
        }

        RCLCPP_INFO(this->get_logger(), "Processing threads started");
    }

    /**
     * @brief Discovery thread - discovers new robots
     */
    void discoveryThread()
    {
        rclcpp::Rate rate(discovery_rate_);
        while (running_ && rclcpp::ok())
        {
            discoverRobots();
            rate.sleep();
        }
    }

    /**
     * @brief Discover new robot topics and subscribe
     */
    void discoverRobots()
    {
        // Get topic list
        auto topic_names = this->get_topic_names_and_types();

        for (const auto& [topic_name, types] : topic_names)
        {
            // Look for submap topics
            if (topic_name.find("/submap") != std::string::npos)
            {
                std::string robot_name = extractRobotName(topic_name);
                if (!robot_name.empty() && robots_.find(robot_name) == robots_.end())
                {
                    addRobot(robot_name);
                }
            }
        }
    }

    /**
     * @brief Extract robot name from topic
     */
    std::string extractRobotName(const std::string& topic)
    {
        // Expected format: /robot_X/submap or /robotX/submap
        size_t start = topic.find('/') + 1;
        size_t end = topic.find('/', start);
        if (end != std::string::npos)
        {
            return topic.substr(start, end - start);
        }
        return "";
    }

    /**
     * @brief Add a new robot to management
     */
    void addRobot(const std::string& robot_name)
    {
        std::lock_guard<std::mutex> lock(robots_mutex_);

        auto robot = std::make_shared<RobotHandle>();
        robot->robot_name = robot_name;
        robot->robot_id = static_cast<int>(robots_.size());
        robot->graph = boost::make_shared<gtsam::NonlinearFactorGraph>();
        robot->initial_values = boost::make_shared<gtsam::Values>();

        // Subscribe to submap topic
        std::string submap_topic = "/" + robot_name + "/submap";
        robot->submap_sub = this->create_subscription<dislam_msgs_ros2::msg::SubMap>(
            submap_topic, 10,
            [this, robot](const dislam_msgs_ros2::msg::SubMap::ConstSharedPtr& msg) {
                this->submapCallback(msg, robot);
            });

        robots_[robot_name] = robot;
        robot_names_.push_back(robot_name);

        // Initialize transform
        map_transforms_.push_back(Eigen::Isometry3d::Identity());

        RCLCPP_INFO(this->get_logger(), "Added robot: %s (ID: %d)", robot_name.c_str(), robot->robot_id);
    }

    /**
     * @brief Submap callback
     */
    void submapCallback(const dislam_msgs_ros2::msg::SubMap::ConstSharedPtr& msg,
                        std::shared_ptr<RobotHandle> robot)
    {
        std::lock_guard<std::mutex> lock(robot->mutex);

        // Convert PointCloud2 to PCL
        PointCloud::Ptr submap(new PointCloud());
        pcl::fromROSMsg(msg->submap, *submap);

        // Store submap
        robot->submaps.push_back(submap);

        // Extract pose
        Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
        pose.translation() << msg->pose.position.x,
                              msg->pose.position.y,
                              msg->pose.position.z;
        Eigen::Quaterniond q(msg->pose.orientation.w,
                             msg->pose.orientation.x,
                             msg->pose.orientation.y,
                             msg->pose.orientation.z);
        pose.linear() = q.toRotationMatrix();
        robot->trajectory.push_back(pose);

        // Update local map
        PointCloud::Ptr transformed(new PointCloud());
        pcl::transformPointCloud(*submap, *transformed, pose.matrix().cast<float>());
        *robot->local_map += *transformed;

        // Downsample
        PointCloud::Ptr filtered(new PointCloud());
        voxel_filter_.setInputCloud(robot->local_map);
        voxel_filter_.filter(*filtered);
        robot->local_map = filtered;

        robot->init_state = true;

        RCLCPP_DEBUG(this->get_logger(), "Received submap from %s, total: %zu",
                     robot->robot_name.c_str(), robot->submaps.size());
    }

    /**
     * @brief Loop info callback
     */
    void loopInfoCallback(const dislam_msgs_ros2::msg::Loops::ConstSharedPtr& msg)
    {
        if (!loop_closure_enable_) return;

        std::lock_guard<std::mutex> lock(graph_mutex_);

        for (const auto& loop : msg->loops)
        {
            RCLCPP_INFO(this->get_logger(), "Received loop closure: %lld <-> %lld",
                        static_cast<long long>(loop.id0), static_cast<long long>(loop.id1));

            // Add loop closure constraint to pose graph
            // (Simplified - full implementation would include ICP verification)
            gtsam::Pose3 relative_pose(
                gtsam::Rot3::Quaternion(loop.pose.orientation.w,
                                        loop.pose.orientation.x,
                                        loop.pose.orientation.y,
                                        loop.pose.orientation.z),
                gtsam::Point3(loop.pose.position.x,
                              loop.pose.position.y,
                              loop.pose.position.z));

            // Add between factor
            gtsam::Symbol key0('a' + (loop.id0 >> 32), loop.id0 & 0xFFFFFFFF);
            gtsam::Symbol key1('a' + (loop.id1 >> 32), loop.id1 & 0xFFFFFFFF);

            global_graph_->add(gtsam::BetweenFactor<gtsam::Pose3>(
                key0, key1, relative_pose, loop_noise_));
        }
    }

    /**
     * @brief Map composing thread
     */
    void mapComposingThread()
    {
        rclcpp::Rate rate(composing_rate_);
        while (running_ && rclcpp::ok())
        {
            composeGlobalMap();
            publishMergedMap();
            rate.sleep();
        }
    }

    /**
     * @brief Compose global map from all robot maps
     */
    void composeGlobalMap()
    {
        std::lock_guard<std::mutex> lock(map_mutex_);
        merged_map_->clear();

        std::lock_guard<std::mutex> robot_lock(robots_mutex_);
        for (size_t i = 0; i < robot_names_.size(); ++i)
        {
            const auto& robot_name = robot_names_[i];
            auto& robot = robots_[robot_name];

            if (!robot->init_state) continue;

            std::lock_guard<std::mutex> rlock(robot->mutex);

            // Transform robot's local map to global frame
            PointCloud::Ptr transformed(new PointCloud());
            pcl::transformPointCloud(*robot->local_map, *transformed,
                                     map_transforms_[i].matrix().cast<float>());
            *merged_map_ += *transformed;
        }

        // Downsample merged map
        if (!merged_map_->empty())
        {
            PointCloud::Ptr filtered(new PointCloud());
            voxel_filter_.setInputCloud(merged_map_);
            voxel_filter_.filter(*filtered);
            merged_map_ = filtered;
        }
    }

    /**
     * @brief Publish merged map
     */
    void publishMergedMap()
    {
        if (merged_map_->empty()) return;

        sensor_msgs::msg::PointCloud2 msg;
        pcl::toROSMsg(*merged_map_, msg);
        msg.header.stamp = this->now();
        msg.header.frame_id = global_map_frame_;
        merged_map_pub_->publish(msg);
    }

    /**
     * @brief Loop closing thread
     */
    void loopClosingThread()
    {
        rclcpp::Rate rate(loop_detection_rate_);
        while (running_ && rclcpp::ok())
        {
            performLoopClosure();
            rate.sleep();
        }
    }

    /**
     * @brief Perform loop closure detection and optimization
     */
    void performLoopClosure()
    {
        // Check if we have enough data
        std::lock_guard<std::mutex> lock(graph_mutex_);

        if (global_graph_->empty()) return;

        // Optimize pose graph
        try
        {
            gtsam::LevenbergMarquardtOptimizer optimizer(*global_graph_, *global_values_);
            gtsam::Values result = optimizer.optimize();

            // Update transforms
            updateTransforms(result);
        }
        catch (const std::exception& e)
        {
            RCLCPP_WARN(this->get_logger(), "Optimization failed: %s", e.what());
        }
    }

    /**
     * @brief Update robot transforms from optimized values
     */
    void updateTransforms(const gtsam::Values& optimized_values)
    {
        std::lock_guard<std::mutex> lock(robots_mutex_);

        for (size_t i = 0; i < robot_names_.size(); ++i)
        {
            gtsam::Symbol key('a' + i, 0);
            if (optimized_values.exists(key))
            {
                gtsam::Pose3 pose = optimized_values.at<gtsam::Pose3>(key);
                map_transforms_[i] = Eigen::Isometry3d(pose.matrix());
            }
        }
    }

    /**
     * @brief TF publish thread
     */
    void tfPublishThread()
    {
        if (!publish_tf_) return;

        rclcpp::Rate rate(tf_publish_rate_);
        while (running_ && rclcpp::ok())
        {
            publishTF();
            rate.sleep();
        }
    }

    /**
     * @brief Publish TF transforms
     */
    void publishTF()
    {
        std::lock_guard<std::mutex> lock(robots_mutex_);

        std::vector<geometry_msgs::msg::TransformStamped> transforms;
        auto now = this->now();

        for (size_t i = 0; i < robot_names_.size(); ++i)
        {
            geometry_msgs::msg::TransformStamped t;
            t.header.stamp = now;
            t.header.frame_id = global_map_frame_;
            t.child_frame_id = robot_names_[i] + "/odom";

            Eigen::Isometry3d& tf = map_transforms_[i];
            t.transform.translation.x = tf.translation().x();
            t.transform.translation.y = tf.translation().y();
            t.transform.translation.z = tf.translation().z();

            Eigen::Quaterniond q(tf.rotation());
            t.transform.rotation.x = q.x();
            t.transform.rotation.y = q.y();
            t.transform.rotation.z = q.z();
            t.transform.rotation.w = q.w();

            transforms.push_back(t);
        }

        if (!transforms.empty())
        {
            tf_broadcaster_->sendTransform(transforms);
        }
    }
};

}  // namespace global_manager_ros2

/**
 * @brief Main entry point
 */
int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<global_manager_ros2::GlobalManagerNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
