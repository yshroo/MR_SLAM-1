#pragma once

#include <functional>
#include <thread>
#include <vector>
#include <string>

namespace mr_slam {
namespace platform {

/**
 * @brief Execute a function in parallel over a range
 * @param start Start of range (inclusive)
 * @param end End of range (exclusive)
 * @param func Function to execute for each index
 * @param grain_size Minimum iterations per thread (default: auto)
 */
void parallelFor(int start, int end,
                 const std::function<void(int)>& func,
                 int grain_size = 0);

/**
 * @brief Execute a function in parallel over a range (compile-time version)
 * @tparam Func Callable type
 * @param start Start of range (inclusive)
 * @param end End of range (exclusive)
 * @param func Function to execute for each index
 */
template<typename Func>
void parallelForEach(int start, int end, Func&& func) {
    parallelFor(start, end, std::forward<Func>(func));
}

/**
 * @brief Set thread name for debugging
 * @param name Thread name (max 15 chars on Linux)
 */
void setThreadName(const std::string& name);

/**
 * @brief Get current thread name
 * @return Thread name or empty string if not set
 */
std::string getThreadName();

}  // namespace platform
}  // namespace mr_slam
