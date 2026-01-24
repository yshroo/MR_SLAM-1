#include "gpu_adapter/backend.hpp"
#include "platform_adapter/config.hpp"

namespace mr_slam {
namespace gpu_adapter {

// Forward declarations
std::unique_ptr<ICPRegistration> createICPRegistrationCPU();

#ifdef MR_SLAM_HAS_CUDA
std::unique_ptr<ICPRegistration> createICPRegistrationCUDA();
#endif

namespace {
    BackendType g_current_backend = BackendType::CPU;
}

std::unique_ptr<ICPRegistration> createICPRegistration() {
#ifdef MR_SLAM_HAS_CUDA
    // Try CUDA first
    auto cuda_impl = createICPRegistrationCUDA();
    if (cuda_impl && cuda_impl->isAvailable()) {
        g_current_backend = BackendType::CUDA;
        return cuda_impl;
    }
#endif

    // Fall back to CPU
    g_current_backend = BackendType::CPU;
    return createICPRegistrationCPU();
}

BackendType getCurrentBackendType() {
    return g_current_backend;
}

std::string getBackendName() {
    switch (g_current_backend) {
        case BackendType::CUDA: return "CUDA";
        case BackendType::Metal: return "Metal";
        case BackendType::CPU:
        default: return "CPU";
    }
}

}  // namespace gpu_adapter
}  // namespace mr_slam
