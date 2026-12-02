cmake_minimum_required(VERSION 3.22)
project(unicorn_mppi_core CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(vehicle_dynamics REQUIRED)
find_package(OpenMP REQUIRED)

option(UNICORN_MPPI_NATIVE "tune the rollout for this CPU" ON)
# Not -ffast-math: that implies finite-math-only, which would delete the isfinite
# guards on the solver output.
set(MPPI_FLAGS -O3 -fno-math-errno -fno-trapping-math -funsafe-math-optimizations)
if(UNICORN_MPPI_NATIVE)
  list(APPEND MPPI_FLAGS -march=native)
endif()

add_library(${PROJECT_NAME} SHARED
  src/track.cpp
  src/critics.cpp
  src/optimizer.cpp
  src/prediction.cpp
  src/latency.cpp
  src/driver.cpp)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_compile_options(${PROJECT_NAME} PRIVATE ${MPPI_FLAGS})
target_link_libraries(${PROJECT_NAME} PUBLIC vehicle_dynamics::vehicle_dynamics
  PRIVATE OpenMP::OpenMP_CXX)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME}
  LIBRARY DESTINATION lib ARCHIVE DESTINATION lib)
install(FILES LICENSE.Apache-2.0 DESTINATION share/${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(vehicle_dynamics)

# offline closed loop on a real map, for tuning and timing (not the evaluation)
add_executable(mppi_track_sim tools/mppi_track_sim.cpp)
target_compile_options(mppi_track_sim PRIVATE -O2)
target_link_libraries(mppi_track_sim ${PROJECT_NAME})
install(TARGETS mppi_track_sim DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS tools/export_track.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_mppi_core test/test_mppi_core.cpp TIMEOUT 120)
  target_link_libraries(test_mppi_core ${PROJECT_NAME})
  target_compile_options(test_mppi_core PRIVATE -O2)
endif()

ament_package()
