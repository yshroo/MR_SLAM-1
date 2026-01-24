#include "platform_adapter/system_info.hpp"
#include "platform_adapter/config.hpp"

#include <thread>
#include <iostream>
#include <algorithm>

#ifdef MR_SLAM_PLATFORM_MACOS
#include <sys/sysctl.h>
#include <mach/mach.h>
#endif

#ifdef MR_SLAM_PLATFORM_LINUX
#include <unistd.h>
#include <fstream>
#endif

namespace mr_slam {
namespace platform {

namespace {

std::size_t getTotalMemory() {
#ifdef MR_SLAM_PLATFORM_MACOS
    int mib[2] = {CTL_HW, HW_MEMSIZE};
    int64_t physical_memory;
    size_t length = sizeof(physical_memory);
    if (sysctl(mib, 2, &physical_memory, &length, nullptr, 0) == 0) {
        return static_cast<std::size_t>(physical_memory);
    }
    return 0;
#elif defined(MR_SLAM_PLATFORM_LINUX)
    long pages = sysconf(_SC_PHYS_PAGES);
    long page_size = sysconf(_SC_PAGE_SIZE);
    if (pages > 0 && page_size > 0) {
        return static_cast<std::size_t>(pages) * static_cast<std::size_t>(page_size);
    }
    return 0;
#else
    return 0;
#endif
}

bool checkCudaAvailable() {
#ifdef MR_SLAM_HAS_CUDA
    // Runtime CUDA check would go here
    // For now, trust compile-time detection
    return true;
#else
    return false;
#endif
}

bool checkMetalAvailable() {
#ifdef MR_SLAM_PLATFORM_MACOS
    // Metal is available on all modern macOS
    return true;
#else
    return false;
#endif
}

}  // namespace

SystemInfo getSystemInfo() {
    SystemInfo info;

    // OS name
#ifdef MR_SLAM_PLATFORM_MACOS
    info.os_name = "macOS";
#elif defined(MR_SLAM_PLATFORM_LINUX)
    info.os_name = "Linux";
#else
    info.os_name = "Unknown";
#endif

    // Architecture
#ifdef MR_SLAM_ARCH_ARM64
    info.arch = "arm64";
#elif defined(MR_SLAM_ARCH_X86_64)
    info.arch = "x86_64";
#else
    info.arch = "unknown";
#endif

    // CPU cores
    info.cpu_cores = static_cast<int>(std::thread::hardware_concurrency());
    if (info.cpu_cores == 0) {
        info.cpu_cores = 1;  // Fallback
    }

    // Memory
    info.total_memory = getTotalMemory();

    // GPU capabilities
    info.has_cuda = checkCudaAvailable();
    info.has_metal = checkMetalAvailable();

    return info;
}

int getOptimalThreadCount() {
    int cores = static_cast<int>(std::thread::hardware_concurrency());
    if (cores == 0) {
        return 4;  // Reasonable default
    }
    // Leave one core free for system tasks
    return std::max(1, cores - 1);
}

void printSystemInfo() {
    SystemInfo info = getSystemInfo();

    std::cout << "=== MR_SLAM System Information ===" << std::endl;
    std::cout << "OS: " << info.os_name << std::endl;
    std::cout << "Architecture: " << info.arch << std::endl;
    std::cout << "CPU Cores: " << info.cpu_cores << std::endl;
    std::cout << "Total Memory: " << (info.total_memory / (1024 * 1024)) << " MB" << std::endl;
    std::cout << "CUDA: " << (info.has_cuda ? "Available" : "Not available") << std::endl;
    std::cout << "Metal: " << (info.has_metal ? "Available" : "Not available") << std::endl;
    std::cout << "==================================" << std::endl;
}

}  // namespace platform
}  // namespace mr_slam
