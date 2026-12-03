cmake_minimum_required(VERSION 3.22)
project(unicorn_gz_worlds)

find_package(ament_cmake REQUIRED)

install(DIRECTORY worlds/
        DESTINATION share/${PROJECT_NAME}/worlds)

install(PROGRAMS
  scripts/map_to_world.py
  DESTINATION lib/${PROJECT_NAME})

ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/hooks/${PROJECT_NAME}.dsv.in")
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/hooks/${PROJECT_NAME}.sh.in")

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(map_to_world test/test_map_to_world.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/scripts
    ENV PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
    TIMEOUT 120)
endif()

ament_package()
