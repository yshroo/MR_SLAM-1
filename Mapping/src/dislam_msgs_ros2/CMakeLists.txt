cmake_minimum_required(VERSION 3.16)
project(dislam_msgs_ros2)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Loop.msg"
  "msg/Loops.msg"
  "msg/SubMap.msg"
  "msg/KeyframeInfo.msg"
  "msg/DiSCO.msg"
  "msg/InterPR.msg"
  "msg/InterPRs.msg"
  "srv/GetInitMap.srv"
  DEPENDENCIES builtin_interfaces geometry_msgs sensor_msgs
)

ament_package()
