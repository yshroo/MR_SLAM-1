cmake_minimum_required(VERSION 3.16)
project(mr_slam VERSION 2.0.0 LANGUAGES CXX)

# C++ Standard
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Build options
option(USE_ROS2 "Build with ROS 2 instead of ROS 1" OFF)
option(BUILD_ROS_ADAPTER "Build ROS adapter (requires ROS)" OFF)
option(BUILD_TESTS "Build unit tests" ON)
option(BUILD_PYTHON "Build Python bindings" OFF)

# CMake module path
list(APPEND CMAKE_MODULE_PATH ${CMAKE_CURRENT_SOURCE_DIR}/cmake)

# Platform detection
include(platform_detection)

# Find dependencies
include(find_dependencies)

# Compiler flags based on platform
if(MR_SLAM_ARCH_ARM64)
    # ARM64 (Apple Silicon / Linux ARM)
    add_compile_options(-march=armv8-a+simd)
elseif(MR_SLAM_ARCH_X86_64)
    # x86_64 with SSE/AVX
    add_compile_options(-msse4.2)
    if(NOT APPLE)
        add_compile_options(-mavx)
    endif()
endif()

# Enable warnings
add_compile_options(-Wall -Wextra -Wpedantic)

# Build common libraries (abstraction layers)
add_subdirectory(common)

# Build tests
if(BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()

# Summary
message(STATUS "")
message(STATUS "=== MR_SLAM Build Configuration ===")
message(STATUS "Version: ${PROJECT_VERSION}")
message(STATUS "ROS 2: ${USE_ROS2}")
message(STATUS "ROS Adapter: ${BUILD_ROS_ADAPTER}")
message(STATUS "Tests: ${BUILD_TESTS}")
message(STATUS "===================================")
