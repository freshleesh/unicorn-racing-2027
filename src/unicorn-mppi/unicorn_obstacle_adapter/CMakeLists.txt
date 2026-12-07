cmake_minimum_required(VERSION 3.22)
project(unicorn_obstacle_adapter CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
# ur_msgs comes from the racestack workspace; the old stack's build must not fail without it
find_package(ur_msgs QUIET)
if(NOT ur_msgs_FOUND)
  message(STATUS "unicorn_obstacle_adapter: ur_msgs not found, nothing to build")
  ament_package()
  return()
endif()
find_package(rclcpp REQUIRED)
find_package(unicorn_mppi_msgs REQUIRED)

add_executable(obstacle_adapter src/obstacle_adapter_node.cpp)
target_include_directories(obstacle_adapter PRIVATE include)
target_link_libraries(obstacle_adapter rclcpp::rclcpp ${ur_msgs_TARGETS} ${unicorn_mppi_msgs_TARGETS})
install(TARGETS obstacle_adapter DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_convert test/test_convert.cpp)
  target_include_directories(test_convert PRIVATE include)
  target_link_libraries(test_convert ${ur_msgs_TARGETS} ${unicorn_mppi_msgs_TARGETS})
endif()

ament_package()
