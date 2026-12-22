cmake_minimum_required(VERSION 3.22)
project(unicorn_mppi_msgs)

find_package(ament_cmake REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  msg/MppiDiagnostics.msg
  msg/GtState.msg
  msg/ObstacleCircles.msg
  msg/ReferenceLine.msg
  msg/LaneState.msg
  DEPENDENCIES std_msgs)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
