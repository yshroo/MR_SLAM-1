#include "gpu_adapter/backend.hpp"
#include "platform_adapter/thread_utils.hpp"

#include <algorithm>
#include <limits>
#include <cmath>

namespace mr_slam {
namespace gpu_adapter {

/**
 * @brief CPU implementation of ICP using point-to-point distance
 */
class ICPRegistrationCPU : public ICPRegistration {
public:
    ICPRegistrationCPU() = default;

    BackendType getType() const override { return BackendType::CPU; }
    std::string getName() const override { return "CPU"; }
    bool isAvailable() const override { return true; }

    void setMaxIterations(int max_iter) override {
        max_iterations_ = std::max(1, max_iter);
    }
    void setTransformationEpsilon(double epsilon) override {
        epsilon_ = std::max(0.0, epsilon);
    }
    void setMaxCorrespondenceDistance(double distance) override {
        max_dist_ = std::max(0.0, distance);
    }

    AlignmentResult align(
        const PointCloud& source,
        const PointCloud& target,
        const Eigen::Matrix4f& initial_guess
    ) override {
        AlignmentResult result;

        if (source.empty() || target.empty()) {
            result.converged = false;
            return result;
        }

        PointCloud transformed = source;
        Eigen::Matrix4f current_transform = initial_guess;

        double prev_error = std::numeric_limits<double>::max();

        for (int iter = 0; iter < max_iterations_; ++iter) {
            // Transform source points
            transformPointCloud(source, transformed, current_transform);

            // Find correspondences
            std::vector<std::pair<int, int>> correspondences;
            std::vector<double> distances;
            findCorrespondences(transformed, target, correspondences, distances);

            if (correspondences.empty()) {
                break;
            }

            // Compute transformation using SVD
            Eigen::Matrix4f delta = computeTransformation(transformed, target, correspondences);

            // Update total transformation
            current_transform = delta * current_transform;

            // Check convergence
            double mean_error = 0;
            for (double d : distances) {
                mean_error += d;
            }
            mean_error /= distances.size();

            double delta_norm = (delta - Eigen::Matrix4f::Identity()).norm();

            if (delta_norm < epsilon_ || std::abs(prev_error - mean_error) < epsilon_) {
                result.converged = true;
                result.iterations = iter + 1;
                break;
            }

            prev_error = mean_error;
            result.iterations = iter + 1;
        }

        result.transformation = current_transform;
        result.fitness_score = computeFitnessScore(source, target, current_transform);

        return result;
    }

private:
    int max_iterations_ = 50;
    double epsilon_ = 1e-6;
    double max_dist_ = 1.0;

    void transformPointCloud(const PointCloud& input, PointCloud& output,
                            const Eigen::Matrix4f& transform) {
        output.points.resize(input.size());

        for (size_t i = 0; i < input.size(); ++i) {
            Eigen::Vector4f pt(input[i].x, input[i].y, input[i].z, 1.0f);
            Eigen::Vector4f pt_t = transform * pt;
            output[i] = Point3D(pt_t.x(), pt_t.y(), pt_t.z(), input[i].intensity);
        }
    }

    void findCorrespondences(const PointCloud& source, const PointCloud& target,
                            std::vector<std::pair<int, int>>& correspondences,
                            std::vector<double>& distances) {
        correspondences.clear();
        distances.clear();

        double max_dist_sq = max_dist_ * max_dist_;

        for (size_t i = 0; i < source.size(); ++i) {
            double min_dist_sq = std::numeric_limits<double>::max();
            int best_j = -1;

            for (size_t j = 0; j < target.size(); ++j) {
                double dx = source[i].x - target[j].x;
                double dy = source[i].y - target[j].y;
                double dz = source[i].z - target[j].z;
                double dist_sq = dx*dx + dy*dy + dz*dz;

                if (dist_sq < min_dist_sq) {
                    min_dist_sq = dist_sq;
                    best_j = static_cast<int>(j);
                }
            }

            if (best_j >= 0 && min_dist_sq < max_dist_sq) {
                correspondences.emplace_back(static_cast<int>(i), best_j);
                distances.push_back(std::sqrt(min_dist_sq));
            }
        }
    }

    Eigen::Matrix4f computeTransformation(const PointCloud& source, const PointCloud& target,
                                          const std::vector<std::pair<int, int>>& correspondences) {
        if (correspondences.size() < 3) {
            return Eigen::Matrix4f::Identity();
        }

        // Compute centroids
        Eigen::Vector3f centroid_src = Eigen::Vector3f::Zero();
        Eigen::Vector3f centroid_tgt = Eigen::Vector3f::Zero();

        for (const auto& corr : correspondences) {
            centroid_src += source[corr.first].toEigen();
            centroid_tgt += target[corr.second].toEigen();
        }

        centroid_src /= static_cast<float>(correspondences.size());
        centroid_tgt /= static_cast<float>(correspondences.size());

        // Compute covariance matrix
        Eigen::Matrix3f H = Eigen::Matrix3f::Zero();

        for (const auto& corr : correspondences) {
            Eigen::Vector3f ps = source[corr.first].toEigen() - centroid_src;
            Eigen::Vector3f pt = target[corr.second].toEigen() - centroid_tgt;
            H += ps * pt.transpose();
        }

        // SVD
        Eigen::JacobiSVD<Eigen::Matrix3f> svd(H, Eigen::ComputeFullU | Eigen::ComputeFullV);
        Eigen::Matrix3f R = svd.matrixV() * svd.matrixU().transpose();

        // Handle reflection
        if (R.determinant() < 0) {
            Eigen::Matrix3f V = svd.matrixV();
            V.col(2) *= -1;
            R = V * svd.matrixU().transpose();
        }

        Eigen::Vector3f t = centroid_tgt - R * centroid_src;

        Eigen::Matrix4f transform = Eigen::Matrix4f::Identity();
        transform.block<3,3>(0,0) = R;
        transform.block<3,1>(0,3) = t;

        return transform;
    }

    double computeFitnessScore(const PointCloud& source, const PointCloud& target,
                               const Eigen::Matrix4f& transform) {
        if (source.empty()) return std::numeric_limits<double>::max();

        double total_error = 0;
        int valid_count = 0;
        double max_dist_sq = max_dist_ * max_dist_;

        for (size_t i = 0; i < source.size(); ++i) {
            Eigen::Vector4f pt(source[i].x, source[i].y, source[i].z, 1.0f);
            Eigen::Vector4f pt_t = transform * pt;

            double min_dist_sq = std::numeric_limits<double>::max();
            for (size_t j = 0; j < target.size(); ++j) {
                double dx = pt_t.x() - target[j].x;
                double dy = pt_t.y() - target[j].y;
                double dz = pt_t.z() - target[j].z;
                double dist_sq = dx*dx + dy*dy + dz*dz;
                min_dist_sq = std::min(min_dist_sq, dist_sq);
            }

            if (min_dist_sq < max_dist_sq) {
                total_error += min_dist_sq;
                valid_count++;
            }
        }

        if (valid_count == 0) return std::numeric_limits<double>::max();
        return total_error / valid_count;
    }
};

// Factory function implementation
std::unique_ptr<ICPRegistration> createICPRegistrationCPU() {
    return std::make_unique<ICPRegistrationCPU>();
}

}  // namespace gpu_adapter
}  // namespace mr_slam
