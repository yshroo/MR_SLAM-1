#pragma once

#include <string>
#include <cstddef>

namespace mr_slam {
namespace platform {

/**
 * @brief System information structure
 */
struct SystemInfo {
    std::string os_name;      ///< "Linux" or "macOS"
    std::string arch;         ///< "x86_64" or "arm64"
    int cpu_cores;            ///< Number of CPU cores
    std::size_t total_memory; ///< Total system memory in bytes
    bool has_cuda;            ///< CUDA runtime available
    bool has_metal;           ///< Metal (macOS GPU) available
};

/**
 * @brief Get current system information
 * @return SystemInfo structure with detected values
 */
SystemInfo getSystemInfo();

/**
 * @brief Get optimal thread count for parallel processing
 * @return Recommended number of threads
 */
int getOptimalThreadCount();

/**
 * @brief Print system information to stdout
 */
void printSystemInfo();

}  // namespace platform
}  // namespace mr_slam
