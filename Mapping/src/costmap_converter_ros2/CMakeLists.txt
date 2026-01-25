cmake_minimum_required(VERSION 3.16)
project(costmap_converter_ros2)

# C++ standard
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Build type
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# Find ROS 2 dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(tf2_ros REQUIRED)

# Find PCL
find_package(PCL REQUIRED COMPONENTS common io filters)

# Check for nav2_costmap_2d (optional)
find_package(nav2_costmap_2d QUIET)
find_package(pluginlib QUIET)

# macOS: Find Python and link explicitly to resolve flat namespace symbols
if(APPLE)
  find_package(Python3 REQUIRED COMPONENTS Development)
  message(STATUS "Python3 library: ${Python3_LIBRARIES}")
endif()

# Include directories
include_directories(
  include
  ${PCL_INCLUDE_DIRS}
)

# Link directories
link_directories(${PCL_LIBRARY_DIRS})

# Main costmap converter node (standalone)
add_executable(costmap_converter_node
  src/costmap_converter_node.cpp
)
ament_target_dependencies(costmap_converter_node
  rclcpp
  sensor_msgs
  std_msgs
  nav_msgs
  pcl_conversions
  tf2_ros
)
target_link_libraries(costmap_converter_node ${PCL_LIBRARIES})

# macOS: Link Python explicitly to resolve flat namespace symbols
if(APPLE AND Python3_LIBRARIES)
  target_link_libraries(costmap_converter_node ${Python3_LIBRARIES})
endif()

# Conditionally build plugins if nav2_costmap_2d is available
if(nav2_costmap_2d_FOUND AND pluginlib_FOUND)
  message(STATUS "nav2_costmap_2d found - building costmap plugins")

  # PointMap Layer library
  add_library(pointmap_layer SHARED
    src/pointmap_layer.cpp
  )
  ament_target_dependencies(pointmap_layer
    rclcpp
    nav2_costmap_2d
    pluginlib
    sensor_msgs
    std_msgs
    pcl_conversions
  )
  target_link_libraries(pointmap_layer ${PCL_LIBRARIES})

  # ElevationMap Layer library
  add_library(elevationmap_layer SHARED
    src/elevationmap_layer.cpp
  )
  ament_target_dependencies(elevationmap_layer
    rclcpp
    nav2_costmap_2d
    pluginlib
    sensor_msgs
    std_msgs
    nav_msgs
  )

  # Install plugin targets
  install(TARGETS
    pointmap_layer
    elevationmap_layer
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin
  )

  # Install plugin description
  install(FILES costmap_plugins.xml
    DESTINATION share/${PROJECT_NAME}
  )

  # Export plugin
  pluginlib_export_plugin_description_file(nav2_costmap_2d costmap_plugins.xml)
else()
  message(STATUS "nav2_costmap_2d not found - building standalone converter only")
endif()

# Install executable
install(TARGETS
  costmap_converter_node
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
