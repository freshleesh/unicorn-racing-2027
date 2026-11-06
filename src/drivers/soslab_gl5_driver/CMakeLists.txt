cmake_minimum_required(VERSION 3.16)
# VERSION = the SOSLAB SDK version it builds (fills the SDK's version.h.in).
project(soslab_gl5_driver VERSION 1.1.0 LANGUAGES CXX)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(Threads REQUIRED)

# ---- Official SOSLAB SDK (github.com/SOSLAB-github/SOSLAB_SDK, v1.1.0), built from source ----
# The SDK checkout has COLCON_IGNORE; only its soslab_api library is compiled here.
set(SOSLAB_SDK_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../soslab_sdk")
set(API_SOURCE_DIR "${SOSLAB_SDK_DIR}/soslab_api")
set(ASIO_INCLUDE_DIR "${API_SOURCE_DIR}/thirdparty/asio1.30.2/")
set(NLOHMANN_JSON_INCLUDE_DIR "${API_SOURCE_DIR}/thirdparty/nlohmann_json/")
set(UTILL_INCLUDE_DIR "${API_SOURCE_DIR}/internal/utill/")
set(INCLUDE_DIR "${API_SOURCE_DIR}/include/")
set(OUTPUT_ROOT_DIR "${CMAKE_CURRENT_BINARY_DIR}/soslab_archive")
set(ARCH_SUFFIX "_x64")
set(LIDAR_LIB_NAME "Lidar${ARCH_SUFFIX}_release")
add_library(Win32Lib INTERFACE)
configure_file(${INCLUDE_DIR}/version.h.in ${INCLUDE_DIR}/version.h @ONLY)
add_subdirectory(${API_SOURCE_DIR} soslab_api)
target_link_libraries(Lidar PRIVATE Threads::Threads)

add_executable(gl5_node src/gl5_node.cpp)
target_include_directories(gl5_node PRIVATE ${INCLUDE_DIR} ${NLOHMANN_JSON_INCLUDE_DIR})
target_link_libraries(gl5_node Lidar Threads::Threads)
ament_target_dependencies(gl5_node rclcpp sensor_msgs)
set_target_properties(gl5_node PROPERTIES INSTALL_RPATH "$ORIGIN/../../lib")

install(TARGETS Lidar LIBRARY DESTINATION lib)
install(TARGETS gl5_node DESTINATION lib/${PROJECT_NAME})

ament_package()
