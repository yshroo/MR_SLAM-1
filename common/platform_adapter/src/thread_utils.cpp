#include "platform_adapter/thread_utils.hpp"
#include "platform_adapter/system_info.hpp"
#include "platform_adapter/config.hpp"

#include <algorithm>
#include <thread>
#include <vector>

#ifdef MR_SLAM_HAS_OPENMP
#include <omp.h>
#endif

#ifdef MR_SLAM_PLATFORM_MACOS
#include <pthread.h>
#endif

#ifdef MR_SLAM_PLATFORM_LINUX
#include <pthread.h>
#endif

namespace mr_slam {
namespace platform {

void parallelFor(int start, int end,
                 const std::function<void(int)>& func,
                 int grain_size) {
    if (start >= end) return;

    const int n = end - start;

#ifdef MR_SLAM_HAS_OPENMP
    if (grain_size > 0) {
        #pragma omp parallel for schedule(static, grain_size)
        for (int i = start; i < end; ++i) {
            func(i);
        }
    } else {
        #pragma omp parallel for
        for (int i = start; i < end; ++i) {
            func(i);
        }
    }
#else
    // Fallback: manual threading
    const int num_threads = std::max(1, getOptimalThreadCount());
    const int chunk_size = grain_size > 0 ? grain_size : std::max(1, n / num_threads);

    if (n <= chunk_size || num_threads == 1) {
        // Sequential execution for small ranges
        for (int i = start; i < end; ++i) {
            func(i);
        }
        return;
    }

    std::vector<std::thread> threads;
    threads.reserve(num_threads);

    int current = start;
    while (current < end) {
        int chunk_end = std::min(current + chunk_size, end);
        threads.emplace_back([&func, current, chunk_end]() {
            for (int i = current; i < chunk_end; ++i) {
                func(i);
            }
        });
        current = chunk_end;
    }

    for (auto& t : threads) {
        t.join();
    }
#endif
}

void setThreadName(const std::string& name) {
#ifdef MR_SLAM_PLATFORM_MACOS
    pthread_setname_np(name.c_str());
#elif defined(MR_SLAM_PLATFORM_LINUX)
    pthread_setname_np(pthread_self(), name.substr(0, 15).c_str());
#endif
}

std::string getThreadName() {
    char name[64] = {0};
#if defined(MR_SLAM_PLATFORM_MACOS) || defined(MR_SLAM_PLATFORM_LINUX)
    pthread_getname_np(pthread_self(), name, sizeof(name));
#endif
    return std::string(name);
}

}  // namespace platform
}  // namespace mr_slam
