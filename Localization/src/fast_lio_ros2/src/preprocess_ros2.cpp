// Preprocess implementation for ROS 2
// Ported from FAST-LIO original ROS 1 implementation
// Removed Livox-specific dependencies, focused on standard PointCloud2

#include "preprocess_ros2.h"
#include <cmath>

#define RETURN0     0x00
#define RETURN0AND1 0x10

Preprocess::Preprocess()
    : feature_enabled(false), lidar_type(VELO16), blind(0.01), point_filter_num(1)
{
    inf_bound = 10;
    N_SCANS = 16;
    SCAN_RATE = 10;
    group_size = 8;
    disA = 0.01;
    disB = 0.1;
    p2l_ratio = 225;
    limit_maxmid = 6.25;
    limit_midmin = 6.25;
    limit_maxmin = 3.24;
    jump_up_limit = 170.0;
    jump_down_limit = 8.0;
    cos160 = 160.0;
    edgea = 2;
    edgeb = 0.1;
    smallp_intersect = 172.5;
    smallp_ratio = 1.2;
    given_offset_time = false;
}

Preprocess::~Preprocess() {}

void Preprocess::set(bool feat_en, int lid_type, double bld, int pfilt_num)
{
    feature_enabled = feat_en;
    lidar_type = lid_type;
    blind = bld;
    point_filter_num = pfilt_num;
}

void Preprocess::process(const sensor_msgs::msg::PointCloud2::SharedPtr& msg, PointCloudXYZI::Ptr& pcl_out)
{
    switch (lidar_type)
    {
        case OUST64:
            oust64_handler(msg);
            break;
        case VELO16:
        default:
            velodyne_handler(msg);
            break;
    }

    *pcl_out = pl_surf;
}

void Preprocess::oust64_handler(const sensor_msgs::msg::PointCloud2::SharedPtr& msg)
{
    pl_surf.clear();
    pl_corn.clear();
    pl_full.clear();
    pcl::PointCloud<ouster_ros::Point> pl_orig;
    pcl::fromROSMsg(*msg, pl_orig);
    int plsize = pl_orig.points.size();
    pl_surf.reserve(plsize);

    /*** These variables only work when no point timestamps are given ***/
    double omega_l = 0.361 * SCAN_RATE;  // rad/s
    std::vector<bool> is_first(N_SCANS, true);
    std::vector<double> yaw_fp(N_SCANS, 0.0);
    std::vector<float> yaw_last(N_SCANS, 0.0);
    std::vector<float> time_last(N_SCANS, 0.0);

    if (pl_orig.points[plsize - 1].t > 0)
    {
        given_offset_time = true;
    }
    else
    {
        given_offset_time = false;
        double yaw_first = atan2(pl_orig.points[0].y, pl_orig.points[0].x) * 57.29578;
        double yaw_end = yaw_first;
        int layer_first = pl_orig.points[0].ring;
        for (uint i = plsize - 1; i > 0; i--)
        {
            if (pl_orig.points[i].ring == layer_first)
            {
                yaw_end = atan2(pl_orig.points[i].y, pl_orig.points[i].x) * 57.29578;
                break;
            }
        }
    }

    for (int i = 0; i < plsize; i++)
    {
        PointType added_pt;
        added_pt.normal_x = 0;
        added_pt.normal_y = 0;
        added_pt.normal_z = 0;
        added_pt.x = pl_orig.points[i].x;
        added_pt.y = pl_orig.points[i].y;
        added_pt.z = pl_orig.points[i].z;
        added_pt.intensity = pl_orig.points[i].intensity;
        added_pt.curvature = pl_orig.points[i].t / 1e6;  // us -> ms

        if (i % point_filter_num == 0)
        {
            if (added_pt.x * added_pt.x + added_pt.y * added_pt.y + added_pt.z * added_pt.z > (blind * blind))
            {
                pl_surf.points.push_back(added_pt);
            }
        }
    }
}

void Preprocess::velodyne_handler(const sensor_msgs::msg::PointCloud2::SharedPtr& msg)
{
    pl_surf.clear();
    pl_corn.clear();
    pl_full.clear();

    pcl::PointCloud<velodyne_ros::Point> pl_orig;
    pcl::fromROSMsg(*msg, pl_orig);
    int plsize = pl_orig.points.size();

    if (plsize == 0)
        return;

    pl_surf.reserve(plsize);

    /*** These variables only work when no point timestamps are given ***/
    double omega_l = 0.361 * SCAN_RATE;
    std::vector<bool> is_first(N_SCANS, true);
    std::vector<double> yaw_fp(N_SCANS, 0.0);
    std::vector<float> yaw_last(N_SCANS, 0.0);
    std::vector<float> time_last(N_SCANS, 0.0);

    if (pl_orig.points[plsize - 1].time > 0)
    {
        given_offset_time = true;
    }
    else
    {
        given_offset_time = false;
        double yaw_first = atan2(pl_orig.points[0].y, pl_orig.points[0].x) * 57.29578;
        double yaw_end = yaw_first;
        int layer_first = pl_orig.points[0].ring;
        for (uint i = plsize - 1; i > 0; i--)
        {
            if (pl_orig.points[i].ring == layer_first)
            {
                yaw_end = atan2(pl_orig.points[i].y, pl_orig.points[i].x) * 57.29578;
                break;
            }
        }
    }

    for (int i = 0; i < plsize; i++)
    {
        PointType added_pt;
        added_pt.normal_x = 0;
        added_pt.normal_y = 0;
        added_pt.normal_z = 0;
        added_pt.x = pl_orig.points[i].x;
        added_pt.y = pl_orig.points[i].y;
        added_pt.z = pl_orig.points[i].z;
        added_pt.intensity = pl_orig.points[i].intensity;
        added_pt.curvature = pl_orig.points[i].time * 1000.0;  // seconds -> ms

        if (!given_offset_time)
        {
            int layer = pl_orig.points[i].ring;
            double yaw_angle = atan2(added_pt.y, added_pt.x) * 57.2957795;

            if (is_first[layer])
            {
                yaw_fp[layer] = yaw_angle;
                is_first[layer] = false;
                added_pt.curvature = 0.0;
                yaw_last[layer] = yaw_angle;
                time_last[layer] = added_pt.curvature;
                continue;
            }

            // Calculate offset time
            if (yaw_angle <= yaw_fp[layer])
            {
                added_pt.curvature = (yaw_fp[layer] - yaw_angle) / omega_l;
            }
            else
            {
                added_pt.curvature = (yaw_fp[layer] - yaw_angle + 360.0) / omega_l;
            }

            if (added_pt.curvature < time_last[layer])
            {
                added_pt.curvature += 360.0 / omega_l;
            }

            yaw_last[layer] = yaw_angle;
            time_last[layer] = added_pt.curvature;
        }

        if (i % point_filter_num == 0)
        {
            if (added_pt.x * added_pt.x + added_pt.y * added_pt.y + added_pt.z * added_pt.z > (blind * blind))
            {
                pl_surf.points.push_back(added_pt);
            }
        }
    }
}

void Preprocess::give_feature(PointCloudXYZI& pl, vector<orgtype>& types)
{
    // Feature extraction logic - simplified for ROS 2 port
    // Full implementation would mirror the original ROS 1 code
}

int Preprocess::plane_judge(const PointCloudXYZI& pl, vector<orgtype>& types, uint i, uint& i_nex, Eigen::Vector3d& curr_direct)
{
    // Plane judgment logic
    return 0;
}

bool Preprocess::small_plane(const PointCloudXYZI& pl, vector<orgtype>& types, uint i_cur, uint& i_nex, Eigen::Vector3d& curr_direct)
{
    // Small plane detection logic
    return false;
}

bool Preprocess::edge_jump_judge(const PointCloudXYZI& pl, vector<orgtype>& types, uint i, Surround nor_dir)
{
    // Edge jump judgment logic
    return false;
}
