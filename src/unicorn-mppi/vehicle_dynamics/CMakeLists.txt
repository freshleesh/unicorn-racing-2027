cmake_minimum_required(VERSION 3.22)
project(vehicle_dynamics CXX)

find_package(ament_cmake REQUIRED)
find_package(yaml-cpp REQUIRED)

add_library(${PROJECT_NAME} INTERFACE)
target_compile_features(${PROJECT_NAME} INTERFACE cxx_std_17)
target_link_libraries(${PROJECT_NAME} INTERFACE yaml-cpp::yaml-cpp)
target_include_directories(${PROJECT_NAME} INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(yaml-cpp)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_vehicle_dynamics test/test_vehicle_dynamics.cpp)
  target_link_libraries(test_vehicle_dynamics ${PROJECT_NAME})
  ament_add_gtest(test_files test/test_files.cpp)
  target_link_libraries(test_files ${PROJECT_NAME})
  target_compile_definitions(test_files PRIVATE WORKSPACE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../../..")
  ament_add_gtest(test_rollout test/test_rollout.cpp)
  target_link_libraries(test_rollout ${PROJECT_NAME})
  target_compile_options(test_rollout PRIVATE -O2)
endif()

ament_package()
