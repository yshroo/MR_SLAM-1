# GPU Adapter Library

# CPU implementation (always built)
add_library(gpu_adapter_cpu
    src/cpu/icp_registration_cpu.cpp
)

target_include_directories(gpu_adapter_cpu
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)

target_link_libraries(gpu_adapter_cpu
    PUBLIC
        Eigen3::Eigen
        mr_slam::platform_adapter
)

# CUDA implementation (optional)
if(MR_SLAM_HAS_CUDA)
    enable_language(CUDA)
    add_library(gpu_adapter_cuda
        src/cuda/icp_registration_cuda.cu
    )
    target_include_directories(gpu_adapter_cuda
        PUBLIC
            $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    )
    target_link_libraries(gpu_adapter_cuda
        PUBLIC
            Eigen3::Eigen
            mr_slam::platform_adapter
    )
    target_compile_definitions(gpu_adapter_cuda PUBLIC MR_SLAM_HAS_CUDA)
endif()

# Main library with factory
add_library(gpu_adapter
    src/backend_factory.cpp
)

target_include_directories(gpu_adapter
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)

target_link_libraries(gpu_adapter
    PUBLIC
        gpu_adapter_cpu
)

if(MR_SLAM_HAS_CUDA)
    target_link_libraries(gpu_adapter PUBLIC gpu_adapter_cuda)
    target_compile_definitions(gpu_adapter PUBLIC MR_SLAM_HAS_CUDA)
endif()

# Export
add_library(mr_slam::gpu_adapter ALIAS gpu_adapter)
