// This is an advanced implementation of the algorithm described in the
// following paper:
//   J. Zhang and S. Singh. LOAM: Lidar Odometry and Mapping in Real-time.
//     Robotics: Science and Systems Conference (RSS). Berkeley, CA, July 2014.

// Modifier: Livox               dev@livoxtech.com
// ROS 2 Port: MR_SLAM Team

// Copyright 2013, Ji Zhang, Carnegie Mellon University
// Further contributions copyright (c) 2016, Southwest Research Institute
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
// 1. Redistributions of source code must retain the above copyright notice,
//    this list of conditions and the following disclaimer.
// 2. Redistributions in binary form must reproduce the above copyright notice,
//    this list of conditions and the following disclaimer in the documentation
//    and/or other materials provided with the distribution.
// 3. Neither the name of the copyright holder nor the names of its
//    contributors may be used to endorse or promote products derived from this
//    software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#include <omp.h>
#include <mutex>
#include <cmath>
#include <thread>
#include <fstream>
#include <csignal>
#include <unistd.h>
#include <string>
#include <memory>
#include <chrono>
#include <functional>

// ROS 2 headers
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

// PCL headers
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl_conversions/pcl_conversions.h>

// Eigen
#include <Eigen/Core>
#include <Eigen/Geometry>

// FAST-LIO specific headers
#include <so3_math.h>
#include <common_lib.h>
#include <ikd-Tree/ikd_Tree.h>
#include "IMU_Processing_ros2.hpp"
#include "preprocess_ros2.h"

// Constants
#define INIT_TIME           (0.1)
#define LASER_POINT_COV     (0.001)
#define MAXN                (720000)
#define PUBFRAME_PERIOD     (20)

using namespace std::chrono_literals;

// Forward declaration for signal handler
static std::atomic<bool> flg_exit{false};

// Forward declaration of FastLioNode for static callback
class FastLioNode;
static FastLioNode* g_fast_lio_node = nullptr;

void SigHandle(int sig)
{
    flg_exit = true;
    RCLCPP_WARN(rclcpp::get_logger("fast_lio"), "Caught signal %d", sig);
}

// Static callback wrapper for EKF h_share_model (defined after class)
void h_share_model_static(state_ikfom& s, esekfom::dyn_share_datastruct<double>& ekfom_data);

/**
 * @brief FastLioNode class - Main ROS 2 node for FAST-LIO odometry
 *
 * This class encapsulates the FAST-LIO LiDAR-Inertial Odometry algorithm
 * as a ROS 2 node, converting the original ROS 1 implementation.
 */
class FastLioNode : public rclcpp::Node
{
public:
    FastLioNode() : Node("fast_lio_node")
    {
        // Set global pointer for static callbacks
        g_fast_lio_node = this;

        // Initialize member variables
        initializeVariables();

        // Declare and load parameters
        loadParameters();

        // Initialize publishers and subscribers
        setupPublishersSubscribers();

        // Initialize algorithm components
        initializeAlgorithm();

        // Create main processing timer
        timer_ = this->create_wall_timer(
            200us,  // 5000 Hz
            std::bind(&FastLioNode::mainLoop, this));

        RCLCPP_INFO(this->get_logger(), "FAST-LIO ROS 2 node initialized");
    }

    ~FastLioNode()
    {
        // Save final point cloud map if enabled
        if (pcl_wait_save_->size() > 0 && pcd_save_en_)
        {
            std::string file_name = "scans.pcd";
            std::string all_points_dir = root_dir_ + "PCD/" + file_name;
            pcl::PCDWriter pcd_writer;
            RCLCPP_INFO(this->get_logger(), "Saving scan to %s", all_points_dir.c_str());
            pcd_writer.writeBinary(all_points_dir, *pcl_wait_save_);
        }

        if (fout_pre_.is_open()) fout_pre_.close();
        if (fout_out_.is_open()) fout_out_.close();
    }

    // Public method for static callback access
    void hShareModel(state_ikfom& s, esekfom::dyn_share_datastruct<double>& ekfom_data);

private:
    /*** ROS 2 Communication ***/
    // Subscribers
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_pcl_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;

    // Publishers
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_laser_cloud_full_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_laser_cloud_full_body_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_laser_cloud_effect_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_laser_cloud_map_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_odom_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_path_;

    // TF broadcaster
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

    // Timer for main loop
    rclcpp::TimerBase::SharedPtr timer_;

    /*** Parameters ***/
    std::string namespace_;
    std::string map_file_path_;
    std::string lid_topic_;
    std::string imu_topic_;
    std::string root_dir_;

    bool path_en_ = true;
    bool scan_pub_en_ = false;
    bool dense_pub_en_ = false;
    bool scan_body_pub_en_ = false;
    bool runtime_pos_log_ = false;
    bool pcd_save_en_ = false;
    bool time_sync_en_ = false;
    bool extrinsic_est_en_ = true;

    int num_max_iterations_ = 4;
    int pcd_save_interval_ = -1;

    double filter_size_corner_min_ = 0.0;
    double filter_size_surf_min_ = 0.0;
    double filter_size_map_min_ = 0.0;
    double fov_deg_ = 0.0;
    double cube_len_ = 0.0;
    double gyr_cov_ = 0.1;
    double acc_cov_ = 0.1;
    double b_gyr_cov_ = 0.0001;
    double b_acc_cov_ = 0.0001;
    float det_range_ = 300.0f;

    std::vector<double> extrin_t_{3, 0.0};
    std::vector<double> extrin_r_{9, 0.0};

    /*** State Variables ***/
    std::mutex mtx_buffer_;
    std::condition_variable sig_buffer_;

    // Buffers
    std::deque<double> time_buffer_;
    std::deque<PointCloudXYZI::Ptr> lidar_buffer_;
    std::deque<sensor_msgs::msg::Imu::SharedPtr> imu_buffer_;

    // Timing
    double kdtree_incremental_time_ = 0.0;
    double kdtree_search_time_ = 0.0;
    double kdtree_delete_time_ = 0.0;
    double match_time_ = 0.0;
    double solve_time_ = 0.0;
    double solve_const_H_time_ = 0.0;

    // Time log arrays
    std::vector<double> T1_;
    std::vector<double> s_plot_;
    std::vector<double> s_plot2_;
    std::vector<double> s_plot3_;
    std::vector<double> s_plot4_;
    std::vector<double> s_plot5_;
    std::vector<double> s_plot6_;
    std::vector<double> s_plot7_;
    std::vector<double> s_plot8_;
    std::vector<double> s_plot9_;
    std::vector<double> s_plot10_;
    std::vector<double> s_plot11_;

    int kdtree_size_st_ = 0;
    int kdtree_size_end_ = 0;
    int add_point_size_ = 0;
    int kdtree_delete_counter_ = 0;
    int time_log_counter_ = 0;

    float res_last_[100000] = {0.0f};
    bool point_selected_surf_[100000] = {false};

    double res_mean_last_ = 0.05;
    double total_residual_ = 0.0;
    double last_timestamp_lidar_ = 0.0;
    double last_timestamp_imu_ = -1.0;
    double lidar_end_time_ = 0.0;
    double first_lidar_time_ = 0.0;
    double total_distance_ = 0.0;
    double lidar_mean_scantime_ = 0.0;
    double timediff_lidar_wrt_imu_ = 0.0;
    double HALF_FOV_COS_ = 0.0;
    double FOV_DEG_ = 0.0;

    int effct_feat_num_ = 0;
    int scan_count_ = 0;
    int publish_count_ = 0;
    int feats_down_size_ = 0;
    int laser_cloud_valid_num_ = 0;
    int pcd_index_ = 0;
    int scan_num_ = 0;
    int frame_num_ = 0;

    bool lidar_pushed_ = false;
    bool flg_first_scan_ = true;
    bool flg_EKF_inited_ = false;
    bool timediff_set_flg_ = false;
    bool localmap_initialized_ = false;

    /*** Point Clouds ***/
    PointCloudXYZI::Ptr feats_from_map_;
    PointCloudXYZI::Ptr feats_undistort_;
    PointCloudXYZI::Ptr feats_down_body_;
    PointCloudXYZI::Ptr feats_down_world_;
    PointCloudXYZI::Ptr normvec_;
    PointCloudXYZI::Ptr laser_cloud_ori_;
    PointCloudXYZI::Ptr corr_normvect_;
    PointCloudXYZI::Ptr feats_array_;
    PointCloudXYZI::Ptr pcl_wait_pub_;
    PointCloudXYZI::Ptr pcl_wait_save_;

    /*** Filters ***/
    pcl::VoxelGrid<PointType> downsize_filter_surf_;
    pcl::VoxelGrid<PointType> downsize_filter_map_;

    /*** KD-Tree ***/
    KD_TREE ikdtree_;

    /*** Geometric Variables ***/
    V3F x_axis_point_body_{LIDAR_SP_LEN, 0.0, 0.0};
    V3F x_axis_point_world_{LIDAR_SP_LEN, 0.0, 0.0};
    V3D euler_cur_;
    V3D position_last_{Zero3d};
    V3D lidar_T_wrt_IMU_{Zero3d};
    M3D lidar_R_wrt_IMU_{Eye3d};

    BoxPointType local_map_points_;
    std::vector<BoxPointType> cub_needrm_;
    std::vector<std::vector<int>> point_search_ind_surf_;
    std::vector<PointVector> nearest_points_;

    /*** EKF ***/
    MeasureGroup measures_;
    esekfom::esekf<state_ikfom, 12, input_ikfom> kf_;
    state_ikfom state_point_;
    vect3 pos_lid_;

    /*** Messages ***/
    nav_msgs::msg::Path path_;
    nav_msgs::msg::Odometry odom_aft_mapped_;
    geometry_msgs::msg::Quaternion geo_quat_;
    geometry_msgs::msg::PoseStamped msg_body_pose_;

    /*** Processors ***/
    std::shared_ptr<Preprocess> p_pre_;
    std::shared_ptr<ImuProcess> p_imu_;

    /*** Debug Files ***/
    FILE* fp_ = nullptr;
    std::ofstream fout_pre_;
    std::ofstream fout_out_;
    std::ofstream fout_dbg_;

    /**
     * @brief Initialize all member variables
     */
    void initializeVariables()
    {
        // Resize time log vectors
        T1_.resize(MAXN);
        s_plot_.resize(MAXN);
        s_plot2_.resize(MAXN);
        s_plot3_.resize(MAXN);
        s_plot4_.resize(MAXN);
        s_plot5_.resize(MAXN);
        s_plot6_.resize(MAXN);
        s_plot7_.resize(MAXN);
        s_plot8_.resize(MAXN);
        s_plot9_.resize(MAXN);
        s_plot10_.resize(MAXN);
        s_plot11_.resize(MAXN);

        // Initialize point clouds
        feats_from_map_.reset(new PointCloudXYZI());
        feats_undistort_.reset(new PointCloudXYZI());
        feats_down_body_.reset(new PointCloudXYZI());
        feats_down_world_.reset(new PointCloudXYZI());
        normvec_.reset(new PointCloudXYZI(100000, 1));
        laser_cloud_ori_.reset(new PointCloudXYZI(100000, 1));
        corr_normvect_.reset(new PointCloudXYZI(100000, 1));
        feats_array_.reset(new PointCloudXYZI());
        pcl_wait_pub_.reset(new PointCloudXYZI(500000, 1));
        pcl_wait_save_.reset(new PointCloudXYZI());

        // Initialize processors
        p_pre_.reset(new Preprocess());
        p_imu_.reset(new ImuProcess());

        // Initialize TF broadcaster
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    }

    /**
     * @brief Declare and load ROS parameters
     */
    void loadParameters()
    {
        // Namespace parameter
        this->declare_parameter<std::string>("namespace", "");
        namespace_ = this->get_parameter("namespace").as_string();
        reformatRobotName(namespace_);

        // Publish parameters
        this->declare_parameter<bool>("publish.path_en", true);
        this->declare_parameter<bool>("publish.scan_publish_en", true);
        this->declare_parameter<bool>("publish.dense_publish_en", true);
        this->declare_parameter<bool>("publish.scan_bodyframe_pub_en", true);

        path_en_ = this->get_parameter("publish.path_en").as_bool();
        scan_pub_en_ = this->get_parameter("publish.scan_publish_en").as_bool();
        dense_pub_en_ = this->get_parameter("publish.dense_publish_en").as_bool();
        scan_body_pub_en_ = this->get_parameter("publish.scan_bodyframe_pub_en").as_bool();

        // Algorithm parameters
        this->declare_parameter<int>("max_iteration", 4);
        this->declare_parameter<std::string>("map_file_path", "");

        num_max_iterations_ = this->get_parameter("max_iteration").as_int();
        map_file_path_ = this->get_parameter("map_file_path").as_string();

        // Common parameters
        this->declare_parameter<std::string>("common.lid_topic", "/livox/lidar");
        this->declare_parameter<std::string>("common.imu_topic", "/livox/imu");
        this->declare_parameter<bool>("common.time_sync_en", false);

        lid_topic_ = this->get_parameter("common.lid_topic").as_string();
        imu_topic_ = this->get_parameter("common.imu_topic").as_string();
        time_sync_en_ = this->get_parameter("common.time_sync_en").as_bool();

        // Filter parameters
        this->declare_parameter<double>("filter_size_corner", 0.5);
        this->declare_parameter<double>("filter_size_surf", 0.5);
        this->declare_parameter<double>("filter_size_map", 0.5);
        this->declare_parameter<double>("cube_side_length", 200.0);

        filter_size_corner_min_ = this->get_parameter("filter_size_corner").as_double();
        filter_size_surf_min_ = this->get_parameter("filter_size_surf").as_double();
        filter_size_map_min_ = this->get_parameter("filter_size_map").as_double();
        cube_len_ = this->get_parameter("cube_side_length").as_double();

        // Mapping parameters
        this->declare_parameter<double>("mapping.det_range", 300.0);
        this->declare_parameter<double>("mapping.fov_degree", 180.0);
        this->declare_parameter<double>("mapping.gyr_cov", 0.1);
        this->declare_parameter<double>("mapping.acc_cov", 0.1);
        this->declare_parameter<double>("mapping.b_gyr_cov", 0.0001);
        this->declare_parameter<double>("mapping.b_acc_cov", 0.0001);
        this->declare_parameter<bool>("mapping.extrinsic_est_en", true);
        this->declare_parameter<std::vector<double>>("mapping.extrinsic_T", std::vector<double>{0.0, 0.0, 0.0});
        this->declare_parameter<std::vector<double>>("mapping.extrinsic_R", std::vector<double>{1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0});

        det_range_ = static_cast<float>(this->get_parameter("mapping.det_range").as_double());
        fov_deg_ = this->get_parameter("mapping.fov_degree").as_double();
        gyr_cov_ = this->get_parameter("mapping.gyr_cov").as_double();
        acc_cov_ = this->get_parameter("mapping.acc_cov").as_double();
        b_gyr_cov_ = this->get_parameter("mapping.b_gyr_cov").as_double();
        b_acc_cov_ = this->get_parameter("mapping.b_acc_cov").as_double();
        extrinsic_est_en_ = this->get_parameter("mapping.extrinsic_est_en").as_bool();
        extrin_t_ = this->get_parameter("mapping.extrinsic_T").as_double_array();
        extrin_r_ = this->get_parameter("mapping.extrinsic_R").as_double_array();

        // Preprocess parameters
        this->declare_parameter<double>("preprocess.blind", 0.01);
        this->declare_parameter<int>("preprocess.lidar_type", 2);  // Default to Velodyne
        this->declare_parameter<int>("preprocess.scan_line", 16);
        this->declare_parameter<int>("preprocess.scan_rate", 10);
        this->declare_parameter<int>("point_filter_num", 2);
        this->declare_parameter<bool>("feature_extract_enable", false);

        p_pre_->blind = this->get_parameter("preprocess.blind").as_double();
        p_pre_->lidar_type = this->get_parameter("preprocess.lidar_type").as_int();
        p_pre_->N_SCANS = this->get_parameter("preprocess.scan_line").as_int();
        p_pre_->SCAN_RATE = this->get_parameter("preprocess.scan_rate").as_int();
        p_pre_->point_filter_num = this->get_parameter("point_filter_num").as_int();
        p_pre_->feature_enabled = this->get_parameter("feature_extract_enable").as_bool();

        // Logging parameters
        this->declare_parameter<bool>("runtime_pos_log_enable", false);
        this->declare_parameter<bool>("pcd_save.pcd_save_en", false);
        this->declare_parameter<int>("pcd_save.interval", -1);

        runtime_pos_log_ = this->get_parameter("runtime_pos_log_enable").as_bool();
        pcd_save_en_ = this->get_parameter("pcd_save.pcd_save_en").as_bool();
        pcd_save_interval_ = this->get_parameter("pcd_save.interval").as_int();

        // Root directory
        root_dir_ = std::string(ROOT_DIR);

        RCLCPP_INFO(this->get_logger(), "Lidar type: %d", p_pre_->lidar_type);
    }

    /**
     * @brief Format namespace string properly
     */
    void reformatRobotName(std::string& ns)
    {
        if (!ns.empty() && ns.front() != '/')
        {
            ns = "/" + ns;
        }
        RCLCPP_INFO(this->get_logger(), "Namespace: %s", ns.c_str());
    }

    /**
     * @brief Setup ROS 2 publishers and subscribers
     */
    void setupPublishersSubscribers()
    {
        // QoS settings
        rclcpp::QoS qos(10);
        qos.reliability(rclcpp::ReliabilityPolicy::BestEffort);

        rclcpp::QoS qos_reliable(100);
        qos_reliable.reliability(rclcpp::ReliabilityPolicy::Reliable);

        // Subscribers
        sub_pcl_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            lid_topic_, qos,
            std::bind(&FastLioNode::standardPclCallback, this, std::placeholders::_1));

        sub_imu_ = this->create_subscription<sensor_msgs::msg::Imu>(
            imu_topic_, qos,
            std::bind(&FastLioNode::imuCallback, this, std::placeholders::_1));

        // Publishers
        std::string topic_prefix = namespace_.empty() ? "" : namespace_;

        pub_laser_cloud_full_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
            topic_prefix + "/cloud_registered", qos_reliable);

        pub_laser_cloud_full_body_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
            topic_prefix + "/cloud_registered_body", qos_reliable);

        pub_laser_cloud_effect_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
            topic_prefix + "/cloud_effected", qos_reliable);

        pub_laser_cloud_map_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
            topic_prefix + "/Laser_map", qos_reliable);

        pub_odom_ = this->create_publisher<nav_msgs::msg::Odometry>(
            topic_prefix + "/Odometry", qos_reliable);

        pub_path_ = this->create_publisher<nav_msgs::msg::Path>(
            topic_prefix + "/path", qos_reliable);

        RCLCPP_INFO(this->get_logger(), "Subscribing to LiDAR: %s", lid_topic_.c_str());
        RCLCPP_INFO(this->get_logger(), "Subscribing to IMU: %s", imu_topic_.c_str());
    }

    /**
     * @brief Initialize FAST-LIO algorithm components
     */
    void initializeAlgorithm()
    {
        // Initialize path message
        path_.header.stamp = this->now();
        path_.header.frame_id = namespace_ + "/camera_init";

        // Calculate FOV parameters
        FOV_DEG_ = (fov_deg_ + 10.0) > 179.9 ? 179.9 : (fov_deg_ + 10.0);
        HALF_FOV_COS_ = cos(FOV_DEG_ * 0.5 * PI_M / 180.0);

        // Initialize surface filters
        std::memset(point_selected_surf_, true, sizeof(point_selected_surf_));
        std::memset(res_last_, -1000.0f, sizeof(res_last_));

        downsize_filter_surf_.setLeafSize(filter_size_surf_min_, filter_size_surf_min_, filter_size_surf_min_);
        downsize_filter_map_.setLeafSize(filter_size_map_min_, filter_size_map_min_, filter_size_map_min_);

        // Set extrinsic parameters
        lidar_T_wrt_IMU_ << VEC_FROM_ARRAY(extrin_t_);
        lidar_R_wrt_IMU_ << MAT_FROM_ARRAY(extrin_r_);

        p_imu_->set_extrinsic(lidar_T_wrt_IMU_, lidar_R_wrt_IMU_);
        p_imu_->set_gyr_cov(V3D(gyr_cov_, gyr_cov_, gyr_cov_));
        p_imu_->set_acc_cov(V3D(acc_cov_, acc_cov_, acc_cov_));
        p_imu_->set_gyr_bias_cov(V3D(b_gyr_cov_, b_gyr_cov_, b_gyr_cov_));
        p_imu_->set_acc_bias_cov(V3D(b_acc_cov_, b_acc_cov_, b_acc_cov_));

        // Initialize EKF
        double epsi[23] = {0.001};
        std::fill(epsi, epsi + 23, 0.001);
        kf_.init_dyn_share(
            get_f, df_dx, df_dw,
            h_share_model_static,
            num_max_iterations_, epsi);

        // Open debug log files
        if (runtime_pos_log_)
        {
            std::string pos_log_dir = root_dir_ + "/Log/pos_log.txt";
            fp_ = fopen(pos_log_dir.c_str(), "w");

            fout_pre_.open(DEBUG_FILE_DIR("mat_pre.txt"), std::ios::out);
            fout_out_.open(DEBUG_FILE_DIR("mat_out.txt"), std::ios::out);
            fout_dbg_.open(DEBUG_FILE_DIR("dbg.txt"), std::ios::out);
        }
    }

    /**
     * @brief Standard PointCloud2 callback (Velodyne, Ouster, etc.)
     */
    void standardPclCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
    {
        std::lock_guard<std::mutex> lock(mtx_buffer_);
        scan_count_++;
        double preprocess_start_time = omp_get_wtime();

        double timestamp = rclcpp::Time(msg->header.stamp).seconds();

        if (timestamp < last_timestamp_lidar_)
        {
            RCLCPP_ERROR(this->get_logger(), "LiDAR loop back, clearing buffer");
            lidar_buffer_.clear();
        }

        PointCloudXYZI::Ptr ptr(new PointCloudXYZI());
        p_pre_->process(msg, ptr);
        lidar_buffer_.push_back(ptr);
        time_buffer_.push_back(timestamp);
        last_timestamp_lidar_ = timestamp;

        s_plot11_[scan_count_] = omp_get_wtime() - preprocess_start_time;
        sig_buffer_.notify_all();
    }

    /**
     * @brief IMU message callback
     */
    void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg_in)
    {
        publish_count_++;

        auto msg = std::make_shared<sensor_msgs::msg::Imu>(*msg_in);

        if (std::abs(timediff_lidar_wrt_imu_) > 0.1 && time_sync_en_)
        {
            double adjusted_time = timediff_lidar_wrt_imu_ + rclcpp::Time(msg_in->header.stamp).seconds();
            msg->header.stamp = rclcpp::Time(static_cast<int64_t>(adjusted_time * 1e9));
        }

        double timestamp = rclcpp::Time(msg->header.stamp).seconds();

        std::lock_guard<std::mutex> lock(mtx_buffer_);

        if (timestamp < last_timestamp_imu_)
        {
            RCLCPP_WARN(this->get_logger(), "IMU loop back, clearing buffer");
            imu_buffer_.clear();
        }

        last_timestamp_imu_ = timestamp;
        imu_buffer_.push_back(msg);
        sig_buffer_.notify_all();
    }

    /**
     * @brief Synchronize LiDAR and IMU measurements
     */
    bool syncPackages(MeasureGroup& meas)
    {
        if (lidar_buffer_.empty() || imu_buffer_.empty())
        {
            return false;
        }

        // Push a lidar scan
        if (!lidar_pushed_)
        {
            meas.lidar = lidar_buffer_.front();
            meas.lidar_beg_time = time_buffer_.front();

            if (meas.lidar->points.size() <= 1)
            {
                lidar_end_time_ = meas.lidar_beg_time;
                RCLCPP_WARN(this->get_logger(), "Too few input point cloud!");
            }
            else if (meas.lidar->points.back().curvature / 1000.0 < 0.5 * lidar_mean_scantime_)
            {
                lidar_end_time_ = meas.lidar_beg_time;
            }
            else
            {
                scan_num_++;
                lidar_end_time_ = meas.lidar_beg_time;
                lidar_mean_scantime_ += (meas.lidar->points.back().curvature / 1000.0 - lidar_mean_scantime_) / scan_num_;
            }

            meas.lidar_end_time = lidar_end_time_;
            lidar_pushed_ = true;
        }

        if (last_timestamp_imu_ < lidar_end_time_)
        {
            return false;
        }

        // Push IMU data
        double imu_time = rclcpp::Time(imu_buffer_.front()->header.stamp).seconds();
        meas.imu.clear();

        while (!imu_buffer_.empty() && imu_time < lidar_end_time_)
        {
            imu_time = rclcpp::Time(imu_buffer_.front()->header.stamp).seconds();
            if (imu_time > lidar_end_time_) break;
            meas.imu.push_back(imu_buffer_.front());
            imu_buffer_.pop_front();
        }

        lidar_buffer_.pop_front();
        time_buffer_.pop_front();
        lidar_pushed_ = false;
        return true;
    }

    /**
     * @brief Transform point from body frame to world frame
     */
    void pointBodyToWorld(const PointType* const pi, PointType* const po)
    {
        V3D p_body(pi->x, pi->y, pi->z);
        V3D p_global(state_point_.rot * (state_point_.offset_R_L_I * p_body + state_point_.offset_T_L_I) + state_point_.pos);

        po->x = p_global(0);
        po->y = p_global(1);
        po->z = p_global(2);
        po->intensity = pi->intensity;
    }

    /**
     * @brief Transform point from body frame to world frame using ikfom state
     */
    void pointBodyToWorldIkfom(const PointType* const pi, PointType* const po, state_ikfom& s)
    {
        V3D p_body(pi->x, pi->y, pi->z);
        V3D p_global(s.rot * (s.offset_R_L_I * p_body + s.offset_T_L_I) + s.pos);

        po->x = p_global(0);
        po->y = p_global(1);
        po->z = p_global(2);
        po->intensity = pi->intensity;
    }

    /**
     * @brief Transform V3F point from body frame to world frame
     */
    void pointBodyToWorld(const V3F& pi, V3F& po)
    {
        V3D p_body(pi[0], pi[1], pi[2]);
        V3D p_global(state_point_.rot * (state_point_.offset_R_L_I * p_body + state_point_.offset_T_L_I) + state_point_.pos);
        po[0] = static_cast<float>(p_global(0));
        po[1] = static_cast<float>(p_global(1));
        po[2] = static_cast<float>(p_global(2));
    }

    /**
     * @brief Transform point for RGB visualization
     */
    void RGBpointBodyToWorld(const PointType* const pi, PointType* const po)
    {
        V3D p_body(pi->x, pi->y, pi->z);
        V3D p_global(state_point_.rot * (state_point_.offset_R_L_I * p_body + state_point_.offset_T_L_I) + state_point_.pos);

        po->x = p_global(0);
        po->y = p_global(1);
        po->z = p_global(2);
        po->intensity = pi->intensity;
    }

    /**
     * @brief Transform point from LiDAR frame to IMU frame
     */
    void RGBpointBodyLidarToIMU(const PointType* const pi, PointType* const po)
    {
        V3D p_body_lidar(pi->x, pi->y, pi->z);
        V3D p_body_imu(state_point_.offset_R_L_I * p_body_lidar + state_point_.offset_T_L_I);

        po->x = p_body_imu(0);
        po->y = p_body_imu(1);
        po->z = p_body_imu(2);
        po->intensity = pi->intensity;
    }

    /**
     * @brief Collect cached points from ikd-tree
     */
    void pointsCacheCollect()
    {
        PointVector points_history;
        ikdtree_.acquire_removed_points(points_history);
        for (size_t i = 0; i < points_history.size(); i++)
        {
            feats_array_->push_back(points_history[i]);
        }
    }

    /**
     * @brief Segment local map based on FOV
     */
    void lasermapFovSegment()
    {
        cub_needrm_.clear();
        kdtree_delete_counter_ = 0;
        kdtree_delete_time_ = 0.0;

        pointBodyToWorld(x_axis_point_body_, x_axis_point_world_);
        V3D pos_LiD = pos_lid_;

        if (!localmap_initialized_)
        {
            for (int i = 0; i < 3; i++)
            {
                local_map_points_.vertex_min[i] = pos_LiD(i) - cube_len_ / 2.0;
                local_map_points_.vertex_max[i] = pos_LiD(i) + cube_len_ / 2.0;
            }
            localmap_initialized_ = true;
            return;
        }

        const float MOV_THRESHOLD = 1.5f;
        float dist_to_map_edge[3][2];
        bool need_move = false;

        for (int i = 0; i < 3; i++)
        {
            dist_to_map_edge[i][0] = std::fabs(pos_LiD(i) - local_map_points_.vertex_min[i]);
            dist_to_map_edge[i][1] = std::fabs(pos_LiD(i) - local_map_points_.vertex_max[i]);
            if (dist_to_map_edge[i][0] <= MOV_THRESHOLD * det_range_ ||
                dist_to_map_edge[i][1] <= MOV_THRESHOLD * det_range_)
            {
                need_move = true;
            }
        }

        if (!need_move) return;

        BoxPointType New_LocalMap_Points = local_map_points_;
        float mov_dist = std::max((cube_len_ - 2.0 * MOV_THRESHOLD * det_range_) * 0.5 * 0.9,
                                  static_cast<double>(det_range_ * (MOV_THRESHOLD - 1)));

        for (int i = 0; i < 3; i++)
        {
            BoxPointType tmp_boxpoints = local_map_points_;
            if (dist_to_map_edge[i][0] <= MOV_THRESHOLD * det_range_)
            {
                New_LocalMap_Points.vertex_max[i] -= mov_dist;
                New_LocalMap_Points.vertex_min[i] -= mov_dist;
                tmp_boxpoints.vertex_min[i] = local_map_points_.vertex_max[i] - mov_dist;
                cub_needrm_.push_back(tmp_boxpoints);
            }
            else if (dist_to_map_edge[i][1] <= MOV_THRESHOLD * det_range_)
            {
                New_LocalMap_Points.vertex_max[i] += mov_dist;
                New_LocalMap_Points.vertex_min[i] += mov_dist;
                tmp_boxpoints.vertex_max[i] = local_map_points_.vertex_min[i] + mov_dist;
                cub_needrm_.push_back(tmp_boxpoints);
            }
        }

        local_map_points_ = New_LocalMap_Points;

        pointsCacheCollect();
        double delete_begin = omp_get_wtime();
        if (!cub_needrm_.empty())
        {
            kdtree_delete_counter_ = ikdtree_.Delete_Point_Boxes(cub_needrm_);
        }
        kdtree_delete_time_ = omp_get_wtime() - delete_begin;
    }

    /**
     * @brief Incrementally update the map
     */
    void mapIncremental()
    {
        PointVector PointToAdd;
        PointVector PointNoNeedDownsample;
        PointToAdd.reserve(feats_down_size_);
        PointNoNeedDownsample.reserve(feats_down_size_);

        for (int i = 0; i < feats_down_size_; i++)
        {
            // Transform to world frame
            pointBodyToWorld(&(feats_down_body_->points[i]), &(feats_down_world_->points[i]));

            // Decide if need to add to map
            if (!nearest_points_[i].empty() && flg_EKF_inited_)
            {
                const PointVector& points_near = nearest_points_[i];
                bool need_add = true;
                PointType mid_point;
                mid_point.x = std::floor(feats_down_world_->points[i].x / filter_size_map_min_) * filter_size_map_min_ + 0.5 * filter_size_map_min_;
                mid_point.y = std::floor(feats_down_world_->points[i].y / filter_size_map_min_) * filter_size_map_min_ + 0.5 * filter_size_map_min_;
                mid_point.z = std::floor(feats_down_world_->points[i].z / filter_size_map_min_) * filter_size_map_min_ + 0.5 * filter_size_map_min_;
                float dist = calc_dist(feats_down_world_->points[i], mid_point);

                if (std::fabs(points_near[0].x - mid_point.x) > 0.5 * filter_size_map_min_ &&
                    std::fabs(points_near[0].y - mid_point.y) > 0.5 * filter_size_map_min_ &&
                    std::fabs(points_near[0].z - mid_point.z) > 0.5 * filter_size_map_min_)
                {
                    PointNoNeedDownsample.push_back(feats_down_world_->points[i]);
                    continue;
                }

                for (int readd_i = 0; readd_i < NUM_MATCH_POINTS; readd_i++)
                {
                    if (points_near.size() < NUM_MATCH_POINTS) break;
                    if (calc_dist(points_near[readd_i], mid_point) < dist)
                    {
                        need_add = false;
                        break;
                    }
                }
                if (need_add) PointToAdd.push_back(feats_down_world_->points[i]);
            }
            else
            {
                PointToAdd.push_back(feats_down_world_->points[i]);
            }
        }

        double st_time = omp_get_wtime();
        add_point_size_ = ikdtree_.Add_Points(PointToAdd, true);
        ikdtree_.Add_Points(PointNoNeedDownsample, false);
        add_point_size_ = PointToAdd.size() + PointNoNeedDownsample.size();
        kdtree_incremental_time_ = omp_get_wtime() - st_time;
    }

    /**
     * @brief Set pose stamp for messages
     */
    template<typename T>
    void setPosestamp(T& out)
    {
        out.pose.position.x = state_point_.pos(0);
        out.pose.position.y = state_point_.pos(1);
        out.pose.position.z = state_point_.pos(2);
        out.pose.orientation.x = geo_quat_.x;
        out.pose.orientation.y = geo_quat_.y;
        out.pose.orientation.z = geo_quat_.z;
        out.pose.orientation.w = geo_quat_.w;
    }

    /**
     * @brief Publish registered point cloud in world frame
     */
    void publishFrameWorld()
    {
        if (scan_pub_en_)
        {
            PointCloudXYZI::Ptr laserCloudFullRes(dense_pub_en_ ? feats_undistort_ : feats_down_body_);
            int size = laserCloudFullRes->points.size();
            PointCloudXYZI::Ptr laserCloudWorld(new PointCloudXYZI(size, 1));

            for (int i = 0; i < size; i++)
            {
                RGBpointBodyToWorld(&laserCloudFullRes->points[i], &laserCloudWorld->points[i]);
            }

            sensor_msgs::msg::PointCloud2 laserCloudmsg;
            pcl::toROSMsg(*laserCloudWorld, laserCloudmsg);
            laserCloudmsg.header.stamp = rclcpp::Time(static_cast<int64_t>(lidar_end_time_ * 1e9));
            laserCloudmsg.header.frame_id = namespace_ + "/camera_init";
            pub_laser_cloud_full_->publish(laserCloudmsg);
            publish_count_ -= PUBFRAME_PERIOD;
        }

        // Save map
        if (pcd_save_en_)
        {
            int size = feats_undistort_->points.size();
            PointCloudXYZI::Ptr laserCloudWorld(new PointCloudXYZI(size, 1));

            for (int i = 0; i < size; i++)
            {
                RGBpointBodyToWorld(&feats_undistort_->points[i], &laserCloudWorld->points[i]);
            }
            *pcl_wait_save_ += *laserCloudWorld;

            static int scan_wait_num = 0;
            scan_wait_num++;
            if (pcl_wait_save_->size() > 0 && pcd_save_interval_ > 0 && scan_wait_num >= pcd_save_interval_)
            {
                pcd_index_++;
                std::string all_points_dir = root_dir_ + "PCD/scans_" + std::to_string(pcd_index_) + ".pcd";
                pcl::PCDWriter pcd_writer;
                RCLCPP_INFO(this->get_logger(), "Saving scan to %s", all_points_dir.c_str());
                pcd_writer.writeBinary(all_points_dir, *pcl_wait_save_);
                pcl_wait_save_->clear();
                scan_wait_num = 0;
            }
        }
    }

    /**
     * @brief Publish registered point cloud in body frame
     */
    void publishFrameBody()
    {
        int size = feats_undistort_->points.size();
        PointCloudXYZI::Ptr laserCloudIMUBody(new PointCloudXYZI(size, 1));

        for (int i = 0; i < size; i++)
        {
            RGBpointBodyLidarToIMU(&feats_undistort_->points[i], &laserCloudIMUBody->points[i]);
        }

        sensor_msgs::msg::PointCloud2 laserCloudmsg;
        pcl::toROSMsg(*laserCloudIMUBody, laserCloudmsg);
        laserCloudmsg.header.stamp = rclcpp::Time(static_cast<int64_t>(lidar_end_time_ * 1e9));
        laserCloudmsg.header.frame_id = namespace_ + "/body";
        pub_laser_cloud_full_body_->publish(laserCloudmsg);
        publish_count_ -= PUBFRAME_PERIOD;
    }

    /**
     * @brief Publish odometry
     */
    void publishOdometry()
    {
        odom_aft_mapped_.header.frame_id = namespace_ + "/camera_init";
        odom_aft_mapped_.child_frame_id = namespace_ + "/body";
        odom_aft_mapped_.header.stamp = rclcpp::Time(static_cast<int64_t>(lidar_end_time_ * 1e9));
        setPosestamp(odom_aft_mapped_.pose);
        pub_odom_->publish(odom_aft_mapped_);

        // Set covariance
        auto P = kf_.get_P();
        for (int i = 0; i < 6; i++)
        {
            int k = i < 3 ? i + 3 : i - 3;
            odom_aft_mapped_.pose.covariance[i * 6 + 0] = P(k, 3);
            odom_aft_mapped_.pose.covariance[i * 6 + 1] = P(k, 4);
            odom_aft_mapped_.pose.covariance[i * 6 + 2] = P(k, 5);
            odom_aft_mapped_.pose.covariance[i * 6 + 3] = P(k, 0);
            odom_aft_mapped_.pose.covariance[i * 6 + 4] = P(k, 1);
            odom_aft_mapped_.pose.covariance[i * 6 + 5] = P(k, 2);
        }

        // Publish TF
        geometry_msgs::msg::TransformStamped transformStamped;
        transformStamped.header.stamp = odom_aft_mapped_.header.stamp;
        transformStamped.header.frame_id = namespace_ + "/camera_init";
        transformStamped.child_frame_id = namespace_ + "/body";
        transformStamped.transform.translation.x = odom_aft_mapped_.pose.pose.position.x;
        transformStamped.transform.translation.y = odom_aft_mapped_.pose.pose.position.y;
        transformStamped.transform.translation.z = odom_aft_mapped_.pose.pose.position.z;
        transformStamped.transform.rotation = odom_aft_mapped_.pose.pose.orientation;

        // Uncomment to broadcast TF
        // tf_broadcaster_->sendTransform(transformStamped);
    }

    /**
     * @brief Publish path
     */
    void publishPath()
    {
        setPosestamp(msg_body_pose_);
        msg_body_pose_.header.stamp = rclcpp::Time(static_cast<int64_t>(lidar_end_time_ * 1e9));
        msg_body_pose_.header.frame_id = namespace_ + "/camera_init";

        // Limit path size to prevent rviz crash
        static int jjj = 0;
        jjj++;
        if (jjj % 10 == 0)
        {
            path_.poses.push_back(msg_body_pose_);
            pub_path_->publish(path_);
        }
    }

    /**
     * @brief Dump LIO state to log file
     */
    void dumpLioStateToLog(FILE* fp)
    {
        if (fp == nullptr) return;

        V3D rot_ang(Log(state_point_.rot.toRotationMatrix()));
        fprintf(fp, "%lf ", measures_.lidar_beg_time - first_lidar_time_);
        fprintf(fp, "%lf %lf %lf ", rot_ang(0), rot_ang(1), rot_ang(2));
        fprintf(fp, "%lf %lf %lf ", state_point_.pos(0), state_point_.pos(1), state_point_.pos(2));
        fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);
        fprintf(fp, "%lf %lf %lf ", state_point_.vel(0), state_point_.vel(1), state_point_.vel(2));
        fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);
        fprintf(fp, "%lf %lf %lf ", state_point_.bg(0), state_point_.bg(1), state_point_.bg(2));
        fprintf(fp, "%lf %lf %lf ", state_point_.ba(0), state_point_.ba(1), state_point_.ba(2));
        fprintf(fp, "%lf %lf %lf ", state_point_.grav[0], state_point_.grav[1], state_point_.grav[2]);
        fprintf(fp, "\r\n");
        fflush(fp);
    }

    /**
     * @brief Main processing loop (called by timer)
     */
    void mainLoop()
    {
        if (flg_exit) return;

        if (!syncPackages(measures_)) return;

        if (flg_first_scan_)
        {
            first_lidar_time_ = measures_.lidar_beg_time;
            p_imu_->first_lidar_time = first_lidar_time_;
            flg_first_scan_ = false;
            return;
        }

        double t0, t1, t2, t3, t5;
        match_time_ = 0;
        kdtree_search_time_ = 0.0;
        solve_time_ = 0;
        solve_const_H_time_ = 0;

        t0 = omp_get_wtime();

        p_imu_->Process(measures_, kf_, feats_undistort_);
        state_point_ = kf_.get_x();
        pos_lid_ = state_point_.pos + state_point_.rot * state_point_.offset_T_L_I;

        if (feats_undistort_->empty() || feats_undistort_ == nullptr)
        {
            RCLCPP_WARN(this->get_logger(), "No point, skip this scan!");
            return;
        }

        flg_EKF_inited_ = (measures_.lidar_beg_time - first_lidar_time_) < INIT_TIME ? false : true;

        // Segment the map in lidar FOV
        lasermapFovSegment();

        // Downsample the feature points in a scan
        downsize_filter_surf_.setInputCloud(feats_undistort_);
        downsize_filter_surf_.filter(*feats_down_body_);
        t1 = omp_get_wtime();
        feats_down_size_ = feats_down_body_->points.size();

        // Initialize the map kdtree
        if (ikdtree_.Root_Node == nullptr)
        {
            if (feats_down_size_ > 5)
            {
                ikdtree_.set_downsample_param(filter_size_map_min_);
                feats_down_world_->resize(feats_down_size_);
                for (int i = 0; i < feats_down_size_; i++)
                {
                    pointBodyToWorld(&(feats_down_body_->points[i]), &(feats_down_world_->points[i]));
                }
                ikdtree_.Build(feats_down_world_->points);
            }
            return;
        }

        int featsFromMapNum = ikdtree_.validnum();
        kdtree_size_st_ = ikdtree_.size();

        // ICP and iterated Kalman filter update
        if (feats_down_size_ < 5)
        {
            RCLCPP_WARN(this->get_logger(), "No point, skip this scan!");
            return;
        }

        normvec_->resize(feats_down_size_);
        feats_down_world_->resize(feats_down_size_);

        V3D ext_euler = SO3ToEuler(state_point_.offset_R_L_I);
        if (fout_pre_.is_open())
        {
            fout_pre_ << std::setw(20) << measures_.lidar_beg_time - first_lidar_time_ << " "
                      << euler_cur_.transpose() << " " << state_point_.pos.transpose() << " "
                      << ext_euler.transpose() << " " << state_point_.offset_T_L_I.transpose() << " "
                      << state_point_.vel.transpose() << " " << state_point_.bg.transpose() << " "
                      << state_point_.ba.transpose() << " " << state_point_.grav << std::endl;
        }

        point_search_ind_surf_.resize(feats_down_size_);
        nearest_points_.resize(feats_down_size_);

        t2 = omp_get_wtime();

        // Iterated state estimation
        double t_update_start = omp_get_wtime();
        double solve_H_time = 0;
        kf_.update_iterated_dyn_share_modified(LASER_POINT_COV, solve_H_time);
        state_point_ = kf_.get_x();
        euler_cur_ = SO3ToEuler(state_point_.rot);
        pos_lid_ = state_point_.pos + state_point_.rot * state_point_.offset_T_L_I;
        geo_quat_.x = state_point_.rot.coeffs()[0];
        geo_quat_.y = state_point_.rot.coeffs()[1];
        geo_quat_.z = state_point_.rot.coeffs()[2];
        geo_quat_.w = state_point_.rot.coeffs()[3];

        double t_update_end = omp_get_wtime();

        // Publish odometry
        publishOdometry();

        // Add the feature points to map kdtree
        t3 = omp_get_wtime();
        mapIncremental();
        t5 = omp_get_wtime();

        // Publish points
        if (path_en_) publishPath();
        if (scan_pub_en_ || pcd_save_en_) publishFrameWorld();
        if (scan_pub_en_ && scan_body_pub_en_) publishFrameBody();

        // Debug variables
        if (runtime_pos_log_)
        {
            frame_num_++;
            kdtree_size_end_ = ikdtree_.size();

            double aver_time_consu = 0, aver_time_icp = 0, aver_time_match = 0;
            double aver_time_incre = 0, aver_time_solve = 0, aver_time_const_H_time = 0;

            aver_time_consu = aver_time_consu * (frame_num_ - 1) / frame_num_ + (t5 - t0) / frame_num_;
            aver_time_icp = aver_time_icp * (frame_num_ - 1) / frame_num_ + (t_update_end - t_update_start) / frame_num_;
            aver_time_match = aver_time_match * (frame_num_ - 1) / frame_num_ + match_time_ / frame_num_;
            aver_time_incre = aver_time_incre * (frame_num_ - 1) / frame_num_ + kdtree_incremental_time_ / frame_num_;
            aver_time_solve = aver_time_solve * (frame_num_ - 1) / frame_num_ + (solve_time_ + solve_H_time) / frame_num_;
            aver_time_const_H_time = aver_time_const_H_time * (frame_num_ - 1) / frame_num_ + solve_time_ / frame_num_;

            T1_[time_log_counter_] = measures_.lidar_beg_time;
            s_plot_[time_log_counter_] = t5 - t0;
            s_plot2_[time_log_counter_] = feats_undistort_->points.size();
            s_plot3_[time_log_counter_] = kdtree_incremental_time_;
            s_plot4_[time_log_counter_] = kdtree_search_time_;
            s_plot5_[time_log_counter_] = kdtree_delete_counter_;
            s_plot6_[time_log_counter_] = kdtree_delete_time_;
            s_plot7_[time_log_counter_] = kdtree_size_st_;
            s_plot8_[time_log_counter_] = kdtree_size_end_;
            s_plot9_[time_log_counter_] = aver_time_consu;
            s_plot10_[time_log_counter_] = add_point_size_;
            time_log_counter_++;

            RCLCPP_INFO(this->get_logger(),
                        "[mapping] time: IMU+Map+Input Downsamp: %.6f ave match: %.6f ave solve: %.6f ave ICP: %.6f map incre: %.6f ave total: %.6f",
                        t1 - t0, aver_time_match, aver_time_solve, t3 - t1, t5 - t3, aver_time_consu);

            ext_euler = SO3ToEuler(state_point_.offset_R_L_I);
            if (fout_out_.is_open())
            {
                fout_out_ << std::setw(20) << measures_.lidar_beg_time - first_lidar_time_ << " "
                          << euler_cur_.transpose() << " " << state_point_.pos.transpose() << " "
                          << ext_euler.transpose() << " " << state_point_.offset_T_L_I.transpose() << " "
                          << state_point_.vel.transpose() << " " << state_point_.bg.transpose() << " "
                          << state_point_.ba.transpose() << " " << state_point_.grav << " "
                          << feats_undistort_->points.size() << std::endl;
            }
            dumpLioStateToLog(fp_);
        }
    }
};

/**
 * @brief h_share_model function for EKF observation model
 */
void FastLioNode::hShareModel(state_ikfom& s, esekfom::dyn_share_datastruct<double>& ekfom_data)
{
    double match_start = omp_get_wtime();
    laser_cloud_ori_->clear();
    corr_normvect_->clear();
    total_residual_ = 0.0;

    // Closest surface search and residual computation
    #ifdef MP_EN
        omp_set_num_threads(MP_PROC_NUM);
        #pragma omp parallel for
    #endif
    for (int i = 0; i < feats_down_size_; i++)
    {
        PointType& point_body = feats_down_body_->points[i];
        PointType& point_world = feats_down_world_->points[i];

        // Transform to world frame
        V3D p_body(point_body.x, point_body.y, point_body.z);
        V3D p_global(s.rot * (s.offset_R_L_I * p_body + s.offset_T_L_I) + s.pos);
        point_world.x = p_global(0);
        point_world.y = p_global(1);
        point_world.z = p_global(2);
        point_world.intensity = point_body.intensity;

        std::vector<float> pointSearchSqDis(NUM_MATCH_POINTS);
        auto& points_near = nearest_points_[i];

        if (ekfom_data.converge)
        {
            // Find the closest surfaces in the map
            ikdtree_.Nearest_Search(point_world, NUM_MATCH_POINTS, points_near, pointSearchSqDis);
            point_selected_surf_[i] = points_near.size() < NUM_MATCH_POINTS ? false :
                                     pointSearchSqDis[NUM_MATCH_POINTS - 1] > 5 ? false : true;
        }

        if (!point_selected_surf_[i]) continue;

        VF(4) pabcd;
        point_selected_surf_[i] = false;
        if (esti_plane(pabcd, points_near, 0.1f))
        {
            float pd2 = pabcd(0) * point_world.x + pabcd(1) * point_world.y + pabcd(2) * point_world.z + pabcd(3);
            float s_weight = 1 - 0.9 * std::fabs(pd2) / std::sqrt(p_body.norm());

            if (s_weight > 0.9)
            {
                point_selected_surf_[i] = true;
                normvec_->points[i].x = pabcd(0);
                normvec_->points[i].y = pabcd(1);
                normvec_->points[i].z = pabcd(2);
                normvec_->points[i].intensity = pd2;
                res_last_[i] = std::abs(pd2);
            }
        }
    }

    effct_feat_num_ = 0;

    for (int i = 0; i < feats_down_size_; i++)
    {
        if (point_selected_surf_[i])
        {
            laser_cloud_ori_->points[effct_feat_num_] = feats_down_body_->points[i];
            corr_normvect_->points[effct_feat_num_] = normvec_->points[i];
            total_residual_ += res_last_[i];
            effct_feat_num_++;
        }
    }

    if (effct_feat_num_ < 1)
    {
        ekfom_data.valid = false;
        RCLCPP_WARN(this->get_logger(), "No effective points!");
        return;
    }

    res_mean_last_ = total_residual_ / effct_feat_num_;
    match_time_ += omp_get_wtime() - match_start;
    double solve_start = omp_get_wtime();

    // Computation of Measurement Jacobian matrix H and measurements vector
    ekfom_data.h_x = Eigen::MatrixXd::Zero(effct_feat_num_, 12);
    ekfom_data.h.resize(effct_feat_num_);

    for (int i = 0; i < effct_feat_num_; i++)
    {
        const PointType& laser_p = laser_cloud_ori_->points[i];
        V3D point_this_be(laser_p.x, laser_p.y, laser_p.z);
        M3D point_be_crossmat;
        point_be_crossmat << SKEW_SYM_MATRX(point_this_be);
        V3D point_this = s.offset_R_L_I * point_this_be + s.offset_T_L_I;
        M3D point_crossmat;
        point_crossmat << SKEW_SYM_MATRX(point_this);

        // Get the normal vector of closest surface/corner
        const PointType& norm_p = corr_normvect_->points[i];
        V3D norm_vec(norm_p.x, norm_p.y, norm_p.z);

        // Calculate the Measurement Jacobian matrix H
        V3D C(s.rot.conjugate() * norm_vec);
        V3D A(point_crossmat * C);
        if (extrinsic_est_en_)
        {
            V3D B(point_be_crossmat * s.offset_R_L_I.conjugate() * C);
            ekfom_data.h_x.block<1, 12>(i, 0) << norm_p.x, norm_p.y, norm_p.z,
                                                 VEC_FROM_ARRAY(A), VEC_FROM_ARRAY(B), VEC_FROM_ARRAY(C);
        }
        else
        {
            ekfom_data.h_x.block<1, 12>(i, 0) << norm_p.x, norm_p.y, norm_p.z,
                                                 VEC_FROM_ARRAY(A), 0.0, 0.0, 0.0, 0.0, 0.0, 0.0;
        }

        // Measurement: distance to the closest surface/corner
        ekfom_data.h(i) = -norm_p.intensity;
    }
    solve_time_ += omp_get_wtime() - solve_start;
}

/**
 * @brief Static wrapper for h_share_model EKF callback
 */
void h_share_model_static(state_ikfom& s, esekfom::dyn_share_datastruct<double>& ekfom_data)
{
    if (g_fast_lio_node != nullptr)
    {
        g_fast_lio_node->hShareModel(s, ekfom_data);
    }
}

/**
 * @brief Main entry point
 */
int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);

    signal(SIGINT, SigHandle);

    auto node = std::make_shared<FastLioNode>();

    rclcpp::spin(node);

    rclcpp::shutdown();
    return 0;
}
