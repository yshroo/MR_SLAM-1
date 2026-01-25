# Unit tests for common libraries

# Platform adapter tests
if(TARGET platform_adapter)
    add_executable(test_platform_adapter
        test_platform_adapter.cpp
    )
    target_link_libraries(test_platform_adapter
        PRIVATE
        platform_adapter
        GTest::gtest_main
    )
    add_test(NAME test_platform_adapter COMMAND test_platform_adapter)
endif()

# GPU adapter tests
if(TARGET gpu_adapter)
    add_executable(test_gpu_adapter
        test_gpu_adapter.cpp
    )
    target_link_libraries(test_gpu_adapter
        PRIVATE
        gpu_adapter
        GTest::gtest_main
    )
    add_test(NAME test_gpu_adapter COMMAND test_gpu_adapter)
endif()

# ROS adapter message type tests (no ROS required)
add_executable(test_ros_adapter_types
    test_ros_adapter.cpp
)
target_include_directories(test_ros_adapter_types
    PRIVATE
    ${CMAKE_SOURCE_DIR}/common/ros_adapter/include
)
target_link_libraries(test_ros_adapter_types
    PRIVATE
    Eigen3::Eigen
    GTest::gtest_main
)
add_test(NAME test_ros_adapter_types COMMAND test_ros_adapter_types)
