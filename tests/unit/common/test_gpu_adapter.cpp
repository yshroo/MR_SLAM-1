#include <gtest/gtest.h>
#include "gpu_adapter/backend.hpp"
#include "gpu_adapter/types.hpp"
#include <cmath>

namespace mr_slam {
namespace gpu_adapter {
namespace test {

class ICPRegistrationTest : public ::testing::Test {
protected:
    std::unique_ptr<ICPRegistration> icp_;

    void SetUp() override {
        icp_ = createICPRegistration();
        ASSERT_NE(icp_, nullptr);
    }

    // Create a simple cube point cloud
    PointCloud createCube(float size, int points_per_edge) {
        PointCloud cloud;
        float step = size / points_per_edge;

        for (int i = 0; i <= points_per_edge; ++i) {
            for (int j = 0; j <= points_per_edge; ++j) {
                for (int k = 0; k <= points_per_edge; ++k) {
                    cloud.addPoint(i * step, j * step, k * step);
                }
            }
        }
        return cloud;
    }

    // Transform a point cloud
    PointCloud transformCloud(const PointCloud& cloud, const Eigen::Matrix4f& T) {
        PointCloud result;
        result.reserve(cloud.size());

        for (const auto& p : cloud.points) {
            Eigen::Vector4f pt(p.x, p.y, p.z, 1.0f);
            Eigen::Vector4f pt_t = T * pt;
            result.addPoint(pt_t.x(), pt_t.y(), pt_t.z(), p.intensity);
        }
        return result;
    }
};

TEST_F(ICPRegistrationTest, BackendIsAvailable) {
    EXPECT_TRUE(icp_->isAvailable());
    EXPECT_FALSE(icp_->getName().empty());
}

TEST_F(ICPRegistrationTest, IdentityAlignment) {
    // Same cloud should align with identity transform
    PointCloud cloud = createCube(1.0f, 5);

    icp_->setMaxIterations(50);
    icp_->setMaxCorrespondenceDistance(0.5);

    AlignmentResult result = icp_->align(cloud, cloud);

    EXPECT_LT(result.fitness_score, 0.01);

    // Should be close to identity
    Eigen::Matrix4f identity = Eigen::Matrix4f::Identity();
    EXPECT_LT((result.transformation - identity).norm(), 0.1);
}

TEST_F(ICPRegistrationTest, TranslationAlignment) {
    // Create target cloud
    PointCloud target = createCube(1.0f, 5);

    // Create source cloud with known translation
    Eigen::Matrix4f true_transform = Eigen::Matrix4f::Identity();
    true_transform(0, 3) = 0.1f;  // Translate X by 0.1
    true_transform(1, 3) = 0.05f; // Translate Y by 0.05

    PointCloud source = transformCloud(target, true_transform);

    icp_->setMaxIterations(100);
    icp_->setMaxCorrespondenceDistance(0.5);
    icp_->setTransformationEpsilon(1e-8);

    // ICP should find inverse transform
    AlignmentResult result = icp_->align(source, target);

    EXPECT_LT(result.fitness_score, 0.01);
}

TEST_F(ICPRegistrationTest, SmallRotationAlignment) {
    PointCloud target = createCube(1.0f, 5);

    // Small rotation around Z axis
    float angle = 0.1f;  // ~5.7 degrees
    Eigen::Matrix4f true_transform = Eigen::Matrix4f::Identity();
    true_transform.block<3,3>(0,0) = Eigen::AngleAxisf(angle, Eigen::Vector3f::UnitZ()).toRotationMatrix();

    PointCloud source = transformCloud(target, true_transform);

    icp_->setMaxIterations(100);
    icp_->setMaxCorrespondenceDistance(0.5);

    AlignmentResult result = icp_->align(source, target);

    EXPECT_LT(result.fitness_score, 0.05);
}

TEST_F(ICPRegistrationTest, EmptyCloudHandling) {
    PointCloud empty;
    PointCloud cube = createCube(1.0f, 5);

    // Should handle gracefully without crashing
    AlignmentResult result1 = icp_->align(empty, cube);
    EXPECT_FALSE(result1.converged);

    AlignmentResult result2 = icp_->align(cube, empty);
    EXPECT_FALSE(result2.converged);
}

}  // namespace test
}  // namespace gpu_adapter
}  // namespace mr_slam
