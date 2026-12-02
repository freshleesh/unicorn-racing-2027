cmake_minimum_required(VERSION 3.22)
project(unicorn_gz_plugins CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(gz-plugin2 QUIET COMPONENTS register)
find_package(gz-sim8 QUIET)
if(NOT gz-plugin2_FOUND OR NOT gz-sim8_FOUND)
  message(WARNING "Gazebo (gz-sim8, gz-plugin2) not found: unicorn_gz_plugins is skipped")
  return()
endif()
foreach(dep yaml-cpp rclcpp sensor_msgs geometry_msgs vesc_msgs nav_msgs rosgraph_msgs std_msgs
    tf2_msgs unicorn_mppi_msgs vehicle_dynamics)
  find_package(${dep} REQUIRED)
endforeach()

add_library(unicorn_vehicle_dynamics_system SHARED src/vehicle_dynamics_system.cpp)
target_link_libraries(unicorn_vehicle_dynamics_system PRIVATE
  gz-sim8::gz-sim8
  gz-plugin2::register
  yaml-cpp::yaml-cpp
  rclcpp::rclcpp
  ${nav_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${vesc_msgs_TARGETS}
  ${rosgraph_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${tf2_msgs_TARGETS}
  ${unicorn_mppi_msgs_TARGETS}
  vehicle_dynamics::vehicle_dynamics)

install(TARGETS unicorn_vehicle_dynamics_system DESTINATION lib/${PROJECT_NAME})

ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/hooks/${PROJECT_NAME}.dsv.in")
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/hooks/${PROJECT_NAME}.sh.in")

ament_package()
