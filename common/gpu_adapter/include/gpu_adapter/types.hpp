#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <vector>
#include <memory>
#include <limits>

namespace mr_slam {
namespace gpu_adapter {

/**
 * @brief 3D Point with optional intensity
 */
struct Point3D {
    float x, y, z;
    float intensity = 0.0f;

    Point3D() : x(0), y(0), z(0), intensity(0) {}
    Point3D(float x_, float y_, float z_, float i_ = 0.0f)
        : x(x_), y(y_), z(z_), intensity(i_) {}

    Eigen::Vector3f toEigen() const {
        return Eigen::Vector3f(x, y, z);
    }

    static Point3D fromEigen(const Eigen::Vector3f& v) {
        return Point3D(v.x(), v.y(), v.z());
    }
};

/**
 * @brief Point cloud container
 */
class PointCloud {
public:
    std::vector<Point3D> points;

    PointCloud() = default;
    explicit PointCloud(size_t reserve_size) {
        points.reserve(reserve_size);
    }

    void addPoint(const Point3D& p) { points.push_back(p); }
    void addPoint(float x, float y, float z, float i = 0.0f) {
        points.emplace_back(x, y, z, i);
    }

    size_t size() const { return points.size(); }
    bool empty() const { return points.empty(); }
    void clear() { points.clear(); }
    void reserve(size_t n) { points.reserve(n); }

    Point3D& operator[](size_t i) { return points[i]; }
    const Point3D& operator[](size_t i) const { return points[i]; }
};

/**
 * @brief 6-DOF Pose (position + orientation)
 */
struct Pose {
    Eigen::Vector3f position;
    Eigen::Quaternionf orientation;

    Pose() : position(Eigen::Vector3f::Zero()),
             orientation(Eigen::Quaternionf::Identity()) {}

    Pose(const Eigen::Vector3f& pos, const Eigen::Quaternionf& rot)
        : position(pos), orientation(rot) {}

    Eigen::Matrix4f toMatrix() const {
        Eigen::Matrix4f m = Eigen::Matrix4f::Identity();
        m.block<3,3>(0,0) = orientation.toRotationMatrix();
        m.block<3,1>(0,3) = position;
        return m;
    }

    static Pose fromMatrix(const Eigen::Matrix4f& m) {
        Pose p;
        p.position = m.block<3,1>(0,3);
        p.orientation = Eigen::Quaternionf(m.block<3,3>(0,0));
        return p;
    }
};

/**
 * @brief ICP alignment result
 */
struct AlignmentResult {
    Eigen::Matrix4f transformation;
    double fitness_score;
    bool converged;
    int iterations;

    AlignmentResult()
        : transformation(Eigen::Matrix4f::Identity()),
          fitness_score(std::numeric_limits<double>::max()),
          converged(false),
          iterations(0) {}
};

}  // namespace gpu_adapter
}  // namespace mr_slam
