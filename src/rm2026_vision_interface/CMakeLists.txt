cmake_minimum_required(VERSION 3.8)
project(rm2026_vision_interface)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/SentryRadarEnemy.msg"
  "msg/SentryRadarMate.msg"
  "msg/SentryRadarOutpost.msg"
  "msg/SentryRadarSnapshot.msg"
  DEPENDENCIES std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
