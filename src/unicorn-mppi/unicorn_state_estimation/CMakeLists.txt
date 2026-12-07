cmake_minimum_required(VERSION 3.22)
project(unicorn_state_estimation CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(vehicle_dynamics REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)
foreach(dep rclcpp rosbag2_cpp std_msgs nav_msgs geometry_msgs sensor_msgs ackermann_msgs vesc_msgs
    tf2 tf2_msgs)
  find_package(${dep} REQUIRED)
endforeach()

add_library(${PROJECT_NAME}_core SHARED
  src/filter.cpp src/history.cpp src/smoother.cpp src/mount.cpp)
target_compile_features(${PROJECT_NAME}_core PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(${PROJECT_NAME}_core PUBLIC vehicle_dynamics::vehicle_dynamics Eigen3::Eigen
  tf2::tf2 ${tf2_msgs_TARGETS})
target_compile_options(${PROJECT_NAME}_core PRIVATE -Wall -Wextra -Wpedantic)

add_library(${PROJECT_NAME}_adapters STATIC src/adapters.cpp)
target_link_libraries(${PROJECT_NAME}_adapters PUBLIC ${PROJECT_NAME}_core rclcpp::rclcpp
  ${std_msgs_TARGETS} ${nav_msgs_TARGETS} ${geometry_msgs_TARGETS} ${sensor_msgs_TARGETS}
  ${ackermann_msgs_TARGETS} ${vesc_msgs_TARGETS} yaml-cpp::yaml-cpp)
add_executable(state_estimator src/estimator_node.cpp)
target_link_libraries(state_estimator ${PROJECT_NAME}_adapters)
add_executable(state_smoother src/smoother_tool.cpp)
target_link_libraries(state_smoother ${PROJECT_NAME}_adapters rosbag2_cpp::rosbag2_cpp)
install(TARGETS state_estimator state_smoother DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME}_core EXPORT export_${PROJECT_NAME} DESTINATION lib)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(vehicle_dynamics Eigen3 tf2 tf2_msgs)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_core test/test_core.cpp)
  ament_add_gtest(test_adapters test/test_adapters.cpp)
  target_include_directories(test_adapters PRIVATE src)
  target_link_libraries(test_adapters ${PROJECT_NAME}_adapters)
  target_compile_definitions(test_adapters PRIVATE
    WORKSPACE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../../.."
    ESTIMATOR_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config")
  target_link_libraries(test_core ${PROJECT_NAME}_core)
  target_include_directories(test_core PRIVATE test)
endif()

ament_package()
