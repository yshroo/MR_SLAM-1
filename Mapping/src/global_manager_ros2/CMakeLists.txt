cmake_minimum_required(VERSION 3.16)
project(global_manager_ros2)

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

# Find ROS 2 dependencies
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
find_package(cv_bridge REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(dislam_msgs_ros2 REQUIRED)

# Find other dependencies
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters registration)
find_package(GTSAM REQUIRED)
find_package(Boost REQUIRED COMPONENTS serialization filesystem timer system program_options thread)

# OpenMP support (optional)
if(APPLE)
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
    include_directories("${LIBOMP_PREFIX}/include")
    link_directories("${LIBOMP_PREFIX}/lib")
    set(OPENMP_LIBRARIES "${LIBOMP_PREFIX}/lib/libomp.dylib")
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS}")
    set(HAVE_OPENMP TRUE)
  else()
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

# CUDA support (optional)
find_package(CUDA QUIET)
if(CUDA_FOUND)
  message(STATUS "CUDA found: ${CUDA_VERSION}")
  add_definitions(-DUSE_CUDA)
  include_directories(${CUDA_INCLUDE_DIRS})
else()
  message(STATUS "CUDA not found - using CPU-only mode")
endif()

# fast_gicp support (optional)
find_package(fast_gicp QUIET)
if(fast_gicp_FOUND)
  message(STATUS "fast_gicp found")
  add_definitions(-DUSE_FAST_GICP)
else()
  message(STATUS "fast_gicp not found - using PCL ICP")
endif()

# FFTW3 support (optional for DiSCO)
find_package(PkgConfig QUIET)
if(PkgConfig_FOUND)
  pkg_check_modules(FFTW3 QUIET fftw3)
endif()
if(FFTW3_FOUND)
  message(STATUS "FFTW3 found")
  add_definitions(-DUSE_FFTW3)
  include_directories(${FFTW3_INCLUDE_DIRS})
else()
  message(STATUS "FFTW3 not found - DiSCO features disabled")
endif()

# macOS: Find Python and link explicitly to resolve flat namespace symbols
if(APPLE)
  find_package(Python3 REQUIRED COMPONENTS Development)
  message(STATUS "Python3 library: ${Python3_LIBRARIES}")
endif()

# Include directories
include_directories(
  include
  include/global_manager
  include/distributed_mapper
  include/pairwise_consistency_maximization
  ${EIGEN3_INCLUDE_DIR}
  ${PCL_INCLUDE_DIRS}
  ${GTSAM_INCLUDE_DIR}
  ${Boost_INCLUDE_DIRS}
)

# Link directories
link_directories(
  ${PCL_LIBRARY_DIRS}
  ${GTSAM_LIBRARY_DIRS}
)

# Define source files exist flag
set(SOURCES_EXIST FALSE)

# Check if main source file exists
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/src/global_manager_ros2.cpp")
  set(SOURCES_EXIST TRUE)
endif()

if(SOURCES_EXIST)
  # Source files
  set(GLOBAL_MANAGER_SOURCES
    src/global_manager_ros2.cpp
  )

  # Main executable
  add_executable(global_manager_node_ros2
    ${GLOBAL_MANAGER_SOURCES}
  )

  target_link_libraries(global_manager_node_ros2
    ${PCL_LIBRARIES}
    gtsam
    ${Boost_LIBRARIES}
  )

  if(HAVE_OPENMP)
    target_link_libraries(global_manager_node_ros2 ${OPENMP_LIBRARIES})
  endif()

  if(FFTW3_FOUND)
    target_link_libraries(global_manager_node_ros2 ${FFTW3_LIBRARIES})
  endif()

  # macOS: Link Python explicitly to resolve flat namespace symbols
  if(APPLE AND Python3_LIBRARIES)
    target_link_libraries(global_manager_node_ros2 ${Python3_LIBRARIES})
  endif()

  ament_target_dependencies(global_manager_node_ros2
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
    cv_bridge
    visualization_msgs
    dislam_msgs_ros2
  )

  # Install executables
  install(TARGETS
    global_manager_node_ros2
    DESTINATION lib/${PROJECT_NAME}
  )
else()
  message(STATUS "global_manager_ros2 source files not yet created - skipping executable build")
endif()

# Install launch and config files
install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
