# Platform Detection for MR_SLAM
# Detects OS, architecture, and available features

# OS Detection
if(APPLE)
    set(MR_SLAM_PLATFORM "macos")
    set(MR_SLAM_PLATFORM_MACOS TRUE CACHE BOOL "Building on macOS")
    set(MR_SLAM_PLATFORM_LINUX FALSE CACHE BOOL "Building on Linux")
elseif(UNIX AND NOT APPLE)
    set(MR_SLAM_PLATFORM "linux")
    set(MR_SLAM_PLATFORM_MACOS FALSE CACHE BOOL "Building on macOS")
    set(MR_SLAM_PLATFORM_LINUX TRUE CACHE BOOL "Building on Linux")
else()
    message(FATAL_ERROR "Unsupported platform. MR_SLAM supports Linux and macOS only.")
endif()

# Architecture Detection
if(CMAKE_SYSTEM_PROCESSOR MATCHES "(arm64|aarch64|ARM64)")
    set(MR_SLAM_ARCH "arm64")
    set(MR_SLAM_ARCH_ARM64 TRUE CACHE BOOL "Building for ARM64")
    set(MR_SLAM_ARCH_X86_64 FALSE CACHE BOOL "Building for x86_64")
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "(x86_64|AMD64|amd64)")
    set(MR_SLAM_ARCH "x86_64")
    set(MR_SLAM_ARCH_ARM64 FALSE CACHE BOOL "Building for ARM64")
    set(MR_SLAM_ARCH_X86_64 TRUE CACHE BOOL "Building for x86_64")
else()
    message(WARNING "Unknown architecture: ${CMAKE_SYSTEM_PROCESSOR}")
    set(MR_SLAM_ARCH "unknown")
endif()

# CUDA Detection
include(CheckLanguage)
check_language(CUDA)
if(CMAKE_CUDA_COMPILER)
    set(MR_SLAM_HAS_CUDA TRUE CACHE BOOL "CUDA is available")
    message(STATUS "CUDA compiler found: ${CMAKE_CUDA_COMPILER}")
else()
    set(MR_SLAM_HAS_CUDA FALSE CACHE BOOL "CUDA is available")
    message(STATUS "CUDA not found - GPU adapter will use CPU implementation")
endif()

# OpenMP Detection
find_package(OpenMP)
if(OpenMP_CXX_FOUND)
    set(MR_SLAM_HAS_OPENMP TRUE CACHE BOOL "OpenMP is available")
else()
    set(MR_SLAM_HAS_OPENMP FALSE CACHE BOOL "OpenMP is available")
endif()

# Report detected configuration
message(STATUS "=== MR_SLAM Platform Configuration ===")
message(STATUS "Platform: ${MR_SLAM_PLATFORM}")
message(STATUS "Architecture: ${MR_SLAM_ARCH}")
message(STATUS "CUDA: ${MR_SLAM_HAS_CUDA}")
message(STATUS "OpenMP: ${MR_SLAM_HAS_OPENMP}")
message(STATUS "======================================")
