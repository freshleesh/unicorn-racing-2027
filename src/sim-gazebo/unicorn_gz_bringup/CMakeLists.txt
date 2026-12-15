cmake_minimum_required(VERSION 3.22)
project(unicorn_gz_bringup)

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  scripts/sim_common.py
  scripts/run_recorder.py
  scripts/run_scenario.py
  scripts/run_identification.py
  scripts/eval_geometry.py
  scripts/failure_metrics.py
  scripts/fault_injector.py
  scripts/make_narrow_map.py
  scripts/localization_emulator.py
  scripts/localization_model.py
  scripts/plant_residual_check.py
  scripts/relocate.py
  scripts/sim_markers.py
  scripts/sim_obstacles.py
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch/ DESTINATION share/${PROJECT_NAME}/launch)
install(DIRECTORY config/ DESTINATION share/${PROJECT_NAME}/config)
install(DIRECTORY rviz/ DESTINATION share/${PROJECT_NAME}/rviz)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  foreach(t eval_geometry localization_model localization_acceptance vehicle_models sim_obstacles remote_view detect)
    ament_add_pytest_test(${t} test/test_${t}.py
      APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/scripts
      ENV PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
      TIMEOUT 300)
  endforeach()
endif()

ament_package()
