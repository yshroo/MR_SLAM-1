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
