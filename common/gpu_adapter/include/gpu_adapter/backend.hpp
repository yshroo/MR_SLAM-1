#pragma once

#include "gpu_adapter/types.hpp"
#include <string>
#include <memory>

namespace mr_slam {
namespace gpu_adapter {

/**
 * @brief Available compute backends
 */
enum class BackendType {
    CPU,
    CUDA,
    Metal  // Future
};

/**
 * @brief Base class for compute backends
 */
class Backend {
public:
    virtual ~Backend() = default;

    /**
     * @brief Get backend type
     */
    virtual BackendType getType() const = 0;

    /**
     * @brief Get backend name for logging
     */
    virtual std::string getName() const = 0;

    /**
     * @brief Check if backend is available at runtime
     */
    virtual bool isAvailable() const = 0;
};

/**
 * @brief ICP Registration interface
 */
class ICPRegistration : public Backend {
public:
    virtual ~ICPRegistration() = default;

    /**
     * @brief Align source point cloud to target
     * @param source Source point cloud (will be transformed)
     * @param target Target point cloud (reference)
     * @param initial_guess Initial transformation estimate
     * @return Alignment result with transformation and fitness
     */
    virtual AlignmentResult align(
        const PointCloud& source,
        const PointCloud& target,
        const Eigen::Matrix4f& initial_guess = Eigen::Matrix4f::Identity()
    ) = 0;

    /**
     * @brief Set maximum iterations
     */
    virtual void setMaxIterations(int max_iter) = 0;

    /**
     * @brief Set convergence tolerance
     */
    virtual void setTransformationEpsilon(double epsilon) = 0;

    /**
     * @brief Set maximum correspondence distance
     */
    virtual void setMaxCorrespondenceDistance(double distance) = 0;
};

/**
 * @brief Factory function to create best available ICP implementation
 */
std::unique_ptr<ICPRegistration> createICPRegistration();

/**
 * @brief Get current backend type
 */
BackendType getCurrentBackendType();

/**
 * @brief Get backend name string
 */
std::string getBackendName();

}  // namespace gpu_adapter
}  // namespace mr_slam
