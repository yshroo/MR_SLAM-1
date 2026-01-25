cmake_minimum_required(VERSION 3.16)
project(fast_lio_ros2)

# C++ standard
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Build type
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# Compiler flags
add_compile_options(-O3)
add_definitions(-DROOT_DIR="${CMAKE_CURRENT_SOURCE_DIR}/")

# Multi-processor support
include(ProcessorCount)
ProcessorCount(N)
message(STATUS "Processor count: ${N}")
if(N GREATER 4)
  add_definitions(-DMP_EN)
  add_definitions(-DMP_PROC_NUM=3)
elseif(N GREATER 3)
  add_definitions(-DMP_EN)
  add_definitions(-DMP_PROC_NUM=2)
else()
  add_definitions(-DMP_PROC_NUM=1)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(dislam_msgs_ros2 REQUIRED)

find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters)
# OpenMP support (handle macOS specifically)
if(APPLE)
  # On macOS with Homebrew's libomp
  execute_process(
    COMMAND brew --prefix libomp
    OUTPUT_VARIABLE LIBOMP_PREFIX
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET
    RESULT_VARIABLE BREW_RESULT
  )
  if(BREW_RESULT EQUAL 0 AND EXISTS "${LIBOMP_PREFIX}")
    message(STATUS "Found libomp at: ${LIBOMP_PREFIX}")
    set(OpenMP_C_FLAGS "-Xpreprocessor -fopenmp")
    set(OpenMP_CXX_FLAGS "-Xpreprocessor -fopenmp")
    set(OpenMP_C_LIB_NAMES "omp")
    set(OpenMP_CXX_LIB_NAMES "omp")
    set(OpenMP_omp_LIBRARY "${LIBOMP_PREFIX}/lib/libomp.dylib")
    include_directories("${LIBOMP_PREFIX}/include")
    link_directories("${LIBOMP_PREFIX}/lib")
    set(OPENMP_LIBRARIES "${LIBOMP_PREFIX}/lib/libomp.dylib")
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS}")
    set(HAVE_OPENMP TRUE)
  else()
    message(STATUS "libomp not found on macOS - OpenMP disabled")
    message(STATUS "Install with: brew install libomp")
    set(HAVE_OPENMP FALSE)
  endif()
else()
  find_package(OpenMP QUIET)
  if(OpenMP_FOUND)
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS}")
    set(OPENMP_LIBRARIES OpenMP::OpenMP_CXX)
    set(HAVE_OPENMP TRUE)
  else()
    set(HAVE_OPENMP FALSE)
  endif()
endif()

# Include directories
include_directories(
  include
  ${EIGEN3_INCLUDE_DIR}
  ${PCL_INCLUDE_DIRS}
)

# Link to original FAST_LIO include for headers
set(FAST_LIO_INCLUDE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../FAST_LIO/include")
if(EXISTS ${FAST_LIO_INCLUDE_DIR})
  include_directories(${FAST_LIO_INCLUDE_DIR})
endif()

# macOS: Find Python and link explicitly to resolve flat namespace symbols
if(APPLE)
  find_package(Python3 REQUIRED COMPONENTS Development)
  message(STATUS "Python3 library: ${Python3_LIBRARIES}")
endif()

# Source files (will be created/ported from FAST_LIO)
set(FAST_LIO_SOURCES
  src/laserMapping_ros2.cpp
  src/preprocess_ros2.cpp
)

# Check if source files exist
set(SOURCES_EXIST TRUE)
foreach(src ${FAST_LIO_SOURCES})
  if(NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/${src}")
    set(SOURCES_EXIST FALSE)
    message(STATUS "Source file not found: ${src}")
  endif()
endforeach()

if(SOURCES_EXIST)
  # ikd-Tree from original FAST_LIO
  set(IKD_TREE_SRC "${CMAKE_CURRENT_SOURCE_DIR}/../FAST_LIO/include/ikd-Tree/ikd_Tree.cpp")

  # Main executable
  add_executable(fastlio_mapping_ros2
    ${FAST_LIO_SOURCES}
    ${IKD_TREE_SRC}
  )

  target_link_libraries(fastlio_mapping_ros2
    ${PCL_LIBRARIES}
  )

  # Link OpenMP if available
  if(HAVE_OPENMP)
    target_link_libraries(fastlio_mapping_ros2 ${OPENMP_LIBRARIES})
  endif()

  # macOS: Link Python explicitly to resolve flat namespace symbols
  if(APPLE AND Python3_LIBRARIES)
    target_link_libraries(fastlio_mapping_ros2 ${Python3_LIBRARIES})
  endif()

  ament_target_dependencies(fastlio_mapping_ros2
    rclcpp
    std_msgs
    sensor_msgs
    geometry_msgs
    nav_msgs
    tf2
    tf2_ros
    tf2_eigen
    tf2_geometry_msgs
    pcl_conversions
    visualization_msgs
  )

  # Install executables
  install(TARGETS
    fastlio_mapping_ros2
    DESTINATION lib/${PROJECT_NAME}
  )
else()
  message(STATUS "FAST_LIO ROS 2 source files not yet created - skipping executable build")
endif()

# LIO Publisher node (always build if source exists)
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/src/lio_publisher_ros2.cpp")
  add_executable(lio_publisher_ros2
    src/lio_publisher_ros2.cpp
  )

  target_link_libraries(lio_publisher_ros2
    ${PCL_LIBRARIES}
  )

  # macOS: Link Python explicitly to resolve flat namespace symbols
  if(APPLE AND Python3_LIBRARIES)
    target_link_libraries(lio_publisher_ros2 ${Python3_LIBRARIES})
  endif()

  ament_target_dependencies(lio_publisher_ros2
    rclcpp
    std_msgs
    sensor_msgs
    geometry_msgs
    nav_msgs
    tf2
    tf2_ros
    tf2_eigen
    tf2_geometry_msgs
    pcl_conversions
    dislam_msgs_ros2
  )

  install(TARGETS
    lio_publisher_ros2
    DESTINATION lib/${PROJECT_NAME}
  )
endif()

# Install launch files
install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
