cmake_minimum_required(VERSION 3.22)
project(unicorn_friction_estimation CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(vehicle_dynamics REQUIRED)
find_package(unicorn_state_estimation REQUIRED)
foreach(dep rclcpp std_msgs nav_msgs sensor_msgs ackermann_msgs yaml-cpp)
  find_package(${dep} REQUIRED)
endforeach()

# header-only estimator: also used by unicorn_mppi_core's offline tool
add_library(${PROJECT_NAME} INTERFACE)
target_compile_features(${PROJECT_NAME} INTERFACE cxx_std_17)
target_include_directories(${PROJECT_NAME} INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(${PROJECT_NAME} INTERFACE vehicle_dynamics::vehicle_dynamics)

add_executable(friction_estimator_node src/friction_estimator_node.cpp)
target_link_libraries(friction_estimator_node ${PROJECT_NAME} rclcpp::rclcpp
  ${std_msgs_TARGETS} ${nav_msgs_TARGETS} ${sensor_msgs_TARGETS} ${ackermann_msgs_TARGETS}
  yaml-cpp::yaml-cpp unicorn_state_estimation::unicorn_state_estimation_core)
install(TARGETS friction_estimator_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(vehicle_dynamics)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_grip_estimator test/test_grip_estimator.cpp)
  target_link_libraries(test_grip_estimator ${PROJECT_NAME})
  target_compile_options(test_grip_estimator PRIVATE -O2)
endif()

ament_package()
