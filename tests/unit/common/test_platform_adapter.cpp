#include <gtest/gtest.h>
#include <atomic>
#include <vector>
#include "platform_adapter/system_info.hpp"
#include "platform_adapter/thread_utils.hpp"
#include "platform_adapter/config.hpp"

namespace mr_slam {
namespace platform {
namespace test {

TEST(SystemInfoTest, GetSystemInfoReturnsValidData) {
    SystemInfo info = getSystemInfo();

    // OS name should be either "Linux" or "macOS"
    EXPECT_TRUE(info.os_name == "Linux" || info.os_name == "macOS");

    // Architecture should be either "x86_64" or "arm64"
    EXPECT_TRUE(info.arch == "x86_64" || info.arch == "arm64");

    // CPU cores should be positive
    EXPECT_GT(info.cpu_cores, 0);

    // Total memory should be positive
    EXPECT_GT(info.total_memory, 0u);
}

TEST(SystemInfoTest, MatchesCompileTimeConfig) {
    SystemInfo info = getSystemInfo();

#ifdef MR_SLAM_PLATFORM_MACOS
    EXPECT_EQ(info.os_name, "macOS");
#endif
#ifdef MR_SLAM_PLATFORM_LINUX
    EXPECT_EQ(info.os_name, "Linux");
#endif
#ifdef MR_SLAM_ARCH_ARM64
    EXPECT_EQ(info.arch, "arm64");
#endif
#ifdef MR_SLAM_ARCH_X86_64
    EXPECT_EQ(info.arch, "x86_64");
#endif
}

TEST(SystemInfoTest, CudaStatusConsistent) {
    SystemInfo info = getSystemInfo();

#ifdef MR_SLAM_HAS_CUDA
    // If compiled with CUDA, runtime check might still fail
    // but we should not crash
    EXPECT_NO_THROW(info.has_cuda);
#else
    // If compiled without CUDA, should always be false
    EXPECT_FALSE(info.has_cuda);
#endif
}

TEST(ThreadUtilsTest, GetOptimalThreadCountIsPositive) {
    int count = getOptimalThreadCount();
    EXPECT_GT(count, 0);
    EXPECT_LE(count, 256);  // Sanity check
}

TEST(ThreadUtilsTest, ParallelForExecutes) {
    std::atomic<int> counter{0};
    const int n = 100;

    parallelFor(0, n, [&counter](int) {
        counter++;
    });

    EXPECT_EQ(counter.load(), n);
}

TEST(ThreadUtilsTest, ParallelForWithGrainSize) {
    std::vector<int> results(1000, 0);

    parallelFor(0, 1000, [&results](int i) {
        results[i] = i * 2;
    }, 100);  // grain size of 100

    for (int i = 0; i < 1000; ++i) {
        EXPECT_EQ(results[i], i * 2);
    }
}

}  // namespace test
}  // namespace platform
}  // namespace mr_slam
