# Platform Adapter Library

# Generate config header
configure_file(
    ${CMAKE_CURRENT_SOURCE_DIR}/include/platform_adapter/config.hpp.in
    ${CMAKE_CURRENT_BINARY_DIR}/include/platform_adapter/config.hpp
    @ONLY
)

# Library sources
add_library(platform_adapter
    src/system_info.cpp
    src/thread_utils.cpp
)

target_include_directories(platform_adapter
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}/include>
        $<INSTALL_INTERFACE:include>
)

target_link_libraries(platform_adapter
    PUBLIC
        Eigen3::Eigen
)

if(MR_SLAM_HAS_OPENMP)
    target_link_libraries(platform_adapter PUBLIC OpenMP::OpenMP_CXX)
endif()

# Export for other modules
add_library(mr_slam::platform_adapter ALIAS platform_adapter)
