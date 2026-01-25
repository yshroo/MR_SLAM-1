#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <vector>
#include <string>
#include "ros_adapter/time.hpp"

namespace mr_slam {
namespace ros_adapter {

/**
 * @brief Standard message header
 */
struct Header {
    Time stamp;
    std::string frame_id;
    uint32_t seq = 0;

    Header() = default;
    Header(const Time& t, const std::string& frame) : stamp(t), frame_id(frame) {}
};

/**
 * @brief 3D Vector
 */
struct Vector3 {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    Vector3() = default;
    Vector3(double x_, double y_, double z_) : x(x_), y(y_), z(z_) {}

    Eigen::Vector3d toEigen() const {
        return Eigen::Vector3d(x, y, z);
    }

    static Vector3 fromEigen(const Eigen::Vector3d& v) {
        return Vector3(v.x(), v.y(), v.z());
    }
};

/**
 * @brief Quaternion orientation
 */
struct Quaternion {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double w = 1.0;

    Quaternion() = default;
    Quaternion(double x_, double y_, double z_, double w_) : x(x_), y(y_), z(z_), w(w_) {}

    Eigen::Quaterniond toEigen() const {
        return Eigen::Quaterniond(w, x, y, z);
    }

    static Quaternion fromEigen(const Eigen::Quaterniond& q) {
        return Quaternion(q.x(), q.y(), q.z(), q.w());
    }
};

/**
 * @brief 3D Point
 */
struct Point {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    Point() = default;
    Point(double x_, double y_, double z_) : x(x_), y(y_), z(z_) {}

    Eigen::Vector3d toEigen() const {
        return Eigen::Vector3d(x, y, z);
    }

    static Point fromEigen(const Eigen::Vector3d& v) {
        return Point(v.x(), v.y(), v.z());
    }
};

/**
 * @brief Pose (position + orientation)
 */
struct Pose {
    Point position;
    Quaternion orientation;

    Pose() = default;
    Pose(const Point& pos, const Quaternion& rot) : position(pos), orientation(rot) {}

    Eigen::Isometry3d toEigen() const {
        Eigen::Isometry3d iso = Eigen::Isometry3d::Identity();
        iso.translation() = position.toEigen();
        iso.linear() = orientation.toEigen().toRotationMatrix();
        return iso;
    }

    static Pose fromEigen(const Eigen::Isometry3d& iso) {
        Pose p;
        p.position = Point::fromEigen(iso.translation());
        p.orientation = Quaternion::fromEigen(Eigen::Quaterniond(iso.linear()));
        return p;
    }
};

/**
 * @brief Pose with covariance
 */
struct PoseWithCovariance {
    Pose pose;
    std::array<double, 36> covariance = {};
};

/**
 * @brief Twist (linear + angular velocity)
 */
struct Twist {
    Vector3 linear;
    Vector3 angular;
};

/**
 * @brief Twist with covariance
 */
struct TwistWithCovariance {
    Twist twist;
    std::array<double, 36> covariance = {};
};

/**
 * @brief Stamped pose
 */
struct PoseStamped {
    Header header;
    Pose pose;
};

/**
 * @brief Odometry message
 */
struct Odometry {
    Header header;
    std::string child_frame_id;
    PoseWithCovariance pose;
    TwistWithCovariance twist;
};

/**
 * @brief Point field descriptor for point clouds
 */
struct PointField {
    std::string name;
    uint32_t offset = 0;
    uint8_t datatype = 0;
    uint32_t count = 1;

    // Datatype constants
    static constexpr uint8_t INT8 = 1;
    static constexpr uint8_t UINT8 = 2;
    static constexpr uint8_t INT16 = 3;
    static constexpr uint8_t UINT16 = 4;
    static constexpr uint8_t INT32 = 5;
    static constexpr uint8_t UINT32 = 6;
    static constexpr uint8_t FLOAT32 = 7;
    static constexpr uint8_t FLOAT64 = 8;
};

/**
 * @brief Point cloud message
 */
struct PointCloud2 {
    Header header;
    uint32_t height = 1;
    uint32_t width = 0;
    std::vector<PointField> fields;
    bool is_bigendian = false;
    uint32_t point_step = 0;
    uint32_t row_step = 0;
    std::vector<uint8_t> data;
    bool is_dense = true;

    size_t size() const { return width * height; }
};

/**
 * @brief IMU message
 */
struct Imu {
    Header header;
    Quaternion orientation;
    std::array<double, 9> orientation_covariance = {};
    Vector3 angular_velocity;
    std::array<double, 9> angular_velocity_covariance = {};
    Vector3 linear_acceleration;
    std::array<double, 9> linear_acceleration_covariance = {};
};

/**
 * @brief Transform (translation + rotation)
 */
struct Transform {
    Vector3 translation;
    Quaternion rotation;

    Eigen::Isometry3d toEigen() const {
        Eigen::Isometry3d iso = Eigen::Isometry3d::Identity();
        iso.translation() = translation.toEigen();
        iso.linear() = rotation.toEigen().toRotationMatrix();
        return iso;
    }

    static Transform fromEigen(const Eigen::Isometry3d& iso) {
        Transform t;
        t.translation = Vector3::fromEigen(iso.translation());
        t.rotation = Quaternion::fromEigen(Eigen::Quaterniond(iso.linear()));
        return t;
    }
};

/**
 * @brief Transform stamped message
 */
struct TransformStamped {
    Header header;
    std::string child_frame_id;
    Transform transform;
};

}  // namespace ros_adapter
}  // namespace mr_slam
