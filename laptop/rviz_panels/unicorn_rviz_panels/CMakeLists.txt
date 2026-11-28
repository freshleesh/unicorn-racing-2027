cmake_minimum_required(VERSION 3.16)
project(unicorn_rviz_panels)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_AUTOMOC ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rviz_common REQUIRED)
find_package(pluginlib REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(ackermann_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(vesc_msgs REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets Charts)

add_library(${PROJECT_NAME} SHARED
  src/yaw_rate_panel.hpp src/yaw_rate_panel.cpp
  src/servo_tune_panel.hpp src/servo_tune_panel.cpp
  src/drive_cmd_panel.hpp src/drive_cmd_panel.cpp
  src/system_panel.hpp src/system_panel.cpp
  src/steer_limit_panel.hpp src/steer_limit_panel.cpp src/esc_stop.hpp
  src/servo_direct_panel.hpp src/servo_direct_panel.cpp
  src/steer_rate_panel.hpp src/steer_rate_panel.cpp src/steer_rate_analysis.hpp
  src/longi_panel.hpp src/longi_panel.cpp src/longi_analysis.hpp
  src/phonedrive_panel.hpp src/phonedrive_panel.cpp
  src/joy_panel.hpp src/joy_panel.cpp
  src/shared_state.hpp)
target_link_libraries(${PROJECT_NAME}
  rclcpp::rclcpp rviz_common::rviz_common pluginlib::pluginlib
  ${sensor_msgs_TARGETS} ${nav_msgs_TARGETS} ${geometry_msgs_TARGETS}
  ${ackermann_msgs_TARGETS} ${rcl_interfaces_TARGETS} ${std_msgs_TARGETS} ${vesc_msgs_TARGETS}
  Qt5::Widgets Qt5::Charts)

# laptop-only end-to-end test against laptop/sim (not installed)
add_executable(longi_sim_harness test/longi_sim_harness.cpp)
target_link_libraries(longi_sim_harness ${PROJECT_NAME} Qt5::Widgets)

pluginlib_export_plugin_description_file(rviz_common plugins.xml)
install(TARGETS ${PROJECT_NAME} LIBRARY DESTINATION lib)
ament_package()
