cmake_minimum_required(VERSION 3.22)
project(unicorn_mppi CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
foreach(dep unicorn_mppi_core unicorn_mppi_msgs vehicle_dynamics rclcpp std_msgs nav_msgs
    geometry_msgs visualization_msgs ackermann_msgs)
  find_package(${dep} REQUIRED)
endforeach()

add_executable(mppi_node src/mppi_node.cpp)
target_link_libraries(mppi_node
  unicorn_mppi_core::unicorn_mppi_core
  vehicle_dynamics::vehicle_dynamics
  rclcpp::rclcpp
  ${nav_msgs_TARGETS} ${geometry_msgs_TARGETS} ${std_msgs_TARGETS}
  ${visualization_msgs_TARGETS} ${ackermann_msgs_TARGETS} ${unicorn_mppi_msgs_TARGETS})

install(TARGETS mppi_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

ament_package()
