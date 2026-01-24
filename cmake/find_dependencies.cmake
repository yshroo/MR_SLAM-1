# Find Dependencies for MR_SLAM

# Required dependencies
find_package(Eigen3 REQUIRED)

# Optional dependencies
find_package(OpenCV QUIET)
if(OpenCV_FOUND)
    set(MR_SLAM_HAS_OPENCV TRUE CACHE BOOL "OpenCV is available")
    message(STATUS "OpenCV found: ${OpenCV_VERSION}")
else()
    set(MR_SLAM_HAS_OPENCV FALSE CACHE BOOL "OpenCV is available")
    message(STATUS "OpenCV not found - some features will be disabled")
endif()

# PCL (optional for standalone common/ build)
find_package(PCL QUIET COMPONENTS common)
if(PCL_FOUND)
    set(MR_SLAM_HAS_PCL TRUE CACHE BOOL "PCL is available")
    message(STATUS "PCL found: ${PCL_VERSION}")
else()
    set(MR_SLAM_HAS_PCL FALSE CACHE BOOL "PCL is available")
    message(STATUS "PCL not found - some features will be disabled")
endif()

# GoogleTest for testing
include(FetchContent)
FetchContent_Declare(
    googletest
    GIT_REPOSITORY https://github.com/google/googletest.git
    GIT_TAG v1.14.0
)
set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(googletest)
