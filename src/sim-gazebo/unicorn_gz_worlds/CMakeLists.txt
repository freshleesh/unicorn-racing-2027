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

ament_package()
