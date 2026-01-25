/**
 * @file point_xyzt.hpp
 * @brief Custom PCL point type with traversability field
 */

#ifndef COSTMAP_CONVERTER_ROS2__POINT_XYZT_HPP_
#define COSTMAP_CONVERTER_ROS2__POINT_XYZT_HPP_

#define PCL_NO_PRECOMPILE

#include <pcl/pcl_macros.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/impl/instantiate.hpp>

#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/impl/voxel_grid.hpp>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/impl/passthrough.hpp>
#include <pcl/kdtree/kdtree.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/kdtree/impl/kdtree_flann.hpp>
#include <pcl/search/impl/kdtree.hpp>

namespace costmap_converter_ros2
{

/**
 * @brief Custom PCL point type with XYZ coordinates and traversability
 */
struct PointXYZT
{
    PCL_ADD_POINT4D;
    float travers;

    PointXYZT() : travers(0.0f) {}

    PointXYZT(const PointXYZT& input)
    {
        this->x = input.x;
        this->y = input.y;
        this->z = input.z;
        this->travers = input.travers;
    }

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
} EIGEN_ALIGN16;

}  // namespace costmap_converter_ros2

POINT_CLOUD_REGISTER_POINT_STRUCT(
    costmap_converter_ros2::PointXYZT,
    (float, x, x)
    (float, y, y)
    (float, z, z)
    (float, travers, travers)
)

// PCL instantiations
PCL_INSTANTIATE(VoxelGrid, costmap_converter_ros2::PointXYZT)
PCL_INSTANTIATE(KdTree, costmap_converter_ros2::PointXYZT)
PCL_INSTANTIATE(KdTreeFLANN, costmap_converter_ros2::PointXYZT)

namespace costmap_converter_ros2
{
typedef pcl::PointCloud<PointXYZT> PointCloudXYZT;
}

#endif  // COSTMAP_CONVERTER_ROS2__POINT_XYZT_HPP_
