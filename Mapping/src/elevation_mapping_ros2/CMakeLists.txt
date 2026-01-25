cmake_minimum_required(VERSION 3.16)
project(elevation_mapping_ros2)

# C++ standard
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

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
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_transport REQUIRED)
find_package(dislam_msgs_ros2 REQUIRED)

# Find grid_map (optional - may not be available in all environments)
find_package(grid_map_core QUIET)
find_package(grid_map_ros QUIET)
find_package(grid_map_msgs QUIET)

# Find other dependencies
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters)
find_package(OpenCV REQUIRED)

# macOS: Find Python for flat namespace symbols
if(APPLE)
  find_package(Python3 REQUIRED COMPONENTS Development)
  message(STATUS "Python3 library: ${Python3_LIBRARIES}")
endif()

# Include directories
include_directories(
  include
  ${EIGEN3_INCLUDE_DIR}
  ${PCL_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)

# Link directories
link_directories(${PCL_LIBRARY_DIRS})

# Check if grid_map is available
if(grid_map_core_FOUND AND grid_map_ros_FOUND)
  message(STATUS "grid_map found - building with full features")
  add_definitions(-DUSE_GRID_MAP)
  set(GRID_MAP_AVAILABLE TRUE)
else()
  message(STATUS "grid_map not found - building simplified version")
  set(GRID_MAP_AVAILABLE FALSE)
endif()

# Source files
set(ELEVATION_MAPPING_SOURCES
  src/elevation_mapping_node.cpp
  src/ElevationMappingRos2.cpp
)

# Main executable
add_executable(elevation_mapping_node
  ${ELEVATION_MAPPING_SOURCES}
)

target_link_libraries(elevation_mapping_node
  ${PCL_LIBRARIES}
  ${OpenCV_LIBRARIES}
)

# macOS: Link Python explicitly
if(APPLE AND Python3_LIBRARIES)
  target_link_libraries(elevation_mapping_node ${Python3_LIBRARIES})
endif()

# ROS 2 dependencies
set(ROS2_DEPS
  rclcpp
  std_msgs
  sensor_msgs
  geometry_msgs
  nav_msgs
  visualization_msgs
  tf2
  tf2_ros
  tf2_eigen
  tf2_geometry_msgs
  message_filters
  pcl_conversions
  cv_bridge
  image_transport
  dislam_msgs_ros2
)

if(GRID_MAP_AVAILABLE)
  list(APPEND ROS2_DEPS grid_map_core grid_map_ros grid_map_msgs)
endif()

ament_target_dependencies(elevation_mapping_node ${ROS2_DEPS})

# Install executables
install(TARGETS
  elevation_mapping_node
  DESTINATION lib/${PROJECT_NAME}
)

# Install headers
install(DIRECTORY include/
  DESTINATION include
)

# Install launch and config files
install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
