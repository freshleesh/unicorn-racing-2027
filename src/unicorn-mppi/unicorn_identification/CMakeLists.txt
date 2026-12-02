cmake_minimum_required(VERSION 3.22)
project(unicorn_identification CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(vehicle_dynamics REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter Development)
set(PYBIND11_FINDPYTHON ON)
find_package(pybind11 CONFIG REQUIRED)

pybind11_add_module(unicorn_identification_vd src/bindings.cpp)
target_link_libraries(unicorn_identification_vd PRIVATE
  vehicle_dynamics::vehicle_dynamics yaml-cpp::yaml-cpp)

ament_get_python_install_dir(PYTHON_INSTALL_DIR)
install(TARGETS unicorn_identification_vd DESTINATION ${PYTHON_INSTALL_DIR})
ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  scripts/maneuver_runner.py
  scripts/ident_fit.py
  scripts/ident_plot.py
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  foreach(t maneuvers safety actuators tyres writing plots)
    ament_add_pytest_test(${t} test/test_${t}.py
      APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_BINARY_DIR}:${CMAKE_CURRENT_SOURCE_DIR}
      ENV PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
      TIMEOUT 600)
  endforeach()
endif()

ament_package()
