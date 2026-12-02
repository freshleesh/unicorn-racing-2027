cmake_minimum_required(VERSION 3.22)
project(unicorn_gz_description)

find_package(ament_cmake REQUIRED)
find_program(XACRO_EXECUTABLE NAMES xacro)
if(NOT XACRO_EXECUTABLE)
  message(WARNING "xacro not found: unicorn_gz_description is skipped")
  return()
endif()

set(MPPI_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../unicorn-mppi/config/SIM")
set(TEAM_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../unicorn_bringup/config")
set(MODEL_FILES
  "${MPPI_DIR}/vehicle.yaml" "${MPPI_DIR}/actuators.yaml"
  "${TEAM_DIR}/sensors_tf.yaml" "${TEAM_DIR}/cmd_gate.yaml")
foreach(f ${MODEL_FILES})
  if(NOT EXISTS "${f}")
    message(FATAL_ERROR "${f} not found: the model cannot be generated.")
  endif()
endforeach()

set(MODEL_XACRO  "${CMAKE_CURRENT_SOURCE_DIR}/xacro/unicorn_f110.sdf.xacro")
set(MODEL_MACROS "${CMAKE_CURRENT_SOURCE_DIR}/xacro/macros/inertia.xacro")
set(MODEL_SDF    "${CMAKE_CURRENT_BINARY_DIR}/model.sdf")

add_custom_command(
  OUTPUT "${MODEL_SDF}"
  COMMAND "${XACRO_EXECUTABLE}" "${MODEL_XACRO}"
          "vehicle:=SIM"
          "vehicle_yaml:=${MPPI_DIR}/vehicle.yaml"
          "actuators_yaml:=${MPPI_DIR}/actuators.yaml"
          "sensors_tf_yaml:=${TEAM_DIR}/sensors_tf.yaml"
          "cmd_gate_yaml:=${TEAM_DIR}/cmd_gate.yaml"
          -o "${MODEL_SDF}"
  DEPENDS "${MODEL_XACRO}" "${MODEL_MACROS}" ${MODEL_FILES}
  COMMENT "xacro -> model.sdf (SIM vehicle files)"
  VERBATIM)
add_custom_target(unicorn_f110_model ALL DEPENDS "${MODEL_SDF}")

install(PROGRAMS scripts/gen_model.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY models/ DESTINATION share/${PROJECT_NAME}/models)
install(FILES "${MODEL_SDF}" DESTINATION share/${PROJECT_NAME}/models/unicorn_f110)
install(DIRECTORY xacro/ DESTINATION share/${PROJECT_NAME}/xacro)

ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/hooks/${PROJECT_NAME}.dsv.in")
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/hooks/${PROJECT_NAME}.sh.in")

ament_package()
