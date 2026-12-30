if(SHIDOU_TARGET_RK3576)
  message(STATUS "shidou_bridge is host/off-board only; skipping on RK3576")
  return()
endif()

set(_shidou_bridge_standalone OFF)
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  cmake_minimum_required(VERSION 3.22)
  project(shidou_bridge VERSION 4.0.0 LANGUAGES CXX)
  set(_shidou_bridge_standalone ON)
  set(CMAKE_CXX_STANDARD 20)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
  set(CMAKE_CXX_EXTENSIONS OFF)
  if(NOT TARGET shidou::compile_options)
    add_library(shidou_compile_options INTERFACE)
    target_compile_features(shidou_compile_options INTERFACE cxx_std_20)
    add_library(shidou::compile_options ALIAS shidou_compile_options)
  endif()
  set(SHIDOU_SDK_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
  set(SHIDOU_SDK_BUILD_TESTS OFF CACHE BOOL "" FORCE)
  if(NOT TARGET shidou_spec AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../../spec/CMakeLists.txt")
    add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../../spec" "${CMAKE_CURRENT_BINARY_DIR}/_shidou_spec")
  endif()
  if(NOT TARGET shidou_sdk AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../cpp/CMakeLists.txt")
    add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../cpp" "${CMAKE_CURRENT_BINARY_DIR}/_shidou_sdk")
  endif()
endif()

if(NOT TARGET shidou_sdk)
  message(FATAL_ERROR "shidou_bridge requires the shidou_sdk C++ target")
endif()

find_package(Threads REQUIRED)

option(SHIDOU_BRIDGE_WITH_ROS2 "Link the real rclcpp transport for Ros2Adapter" OFF)
option(SHIDOU_BRIDGE_WITH_ZENOH_C "Link the real zenoh-c transport for ZenohExtAdapter" OFF)

if(_shidou_bridge_standalone
   AND DEFINED ENV{AMENT_PREFIX_PATH}
   AND NOT "$ENV{AMENT_PREFIX_PATH}" STREQUAL ""
   AND NOT SHIDOU_BRIDGE_WITH_ROS2)
  set(SHIDOU_BRIDGE_WITH_ROS2 ON)
endif()

set(SHIDOU_BRIDGE_WITH_ROS2_BUILT OFF)
set(SHIDOU_BRIDGE_WITH_ZENOH_C_BUILT OFF)

set(_shidou_bridge_sources
  src/sn.cpp
  src/config.cpp
  src/codec.cpp
  src/sim_loopback.cpp
  src/loopback_adapter.cpp
  src/bridge.cpp
  src/ros2_adapter.cpp
  src/zenoh_ext_adapter.cpp)

if(SHIDOU_BRIDGE_WITH_ROS2)
  if(NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/src/ros2_real.cpp")
    message(FATAL_ERROR
      "SHIDOU_BRIDGE_WITH_ROS2=ON requires src/ros2_real.cpp defining "
      "shidou::bridge::make_real_ros2_adapter(); see sdk/bridge/README.md")
  endif()
  find_package(ament_cmake REQUIRED)
  find_package(rclcpp REQUIRED)
  find_package(sensor_msgs REQUIRED)
  find_package(nav_msgs REQUIRED)
  find_package(geometry_msgs REQUIRED)
  find_package(std_msgs REQUIRED)
  find_package(std_srvs REQUIRED)
  find_package(tf2_msgs REQUIRED)
  find_package(control_msgs REQUIRED)
  find_package(trajectory_msgs REQUIRED)
  find_package(rosidl_default_runtime REQUIRED)
  find_package(rclcpp_action REQUIRED)
  list(APPEND _shidou_bridge_sources src/ros2_real.cpp)
  set(SHIDOU_BRIDGE_WITH_ROS2_BUILT ON)
endif()

if(SHIDOU_BRIDGE_WITH_ZENOH_C)
  if(NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/src/zenoh_real.cpp")
    message(FATAL_ERROR
      "SHIDOU_BRIDGE_WITH_ZENOH_C=ON requires src/zenoh_real.cpp defining "
      "shidou::bridge::make_real_zenoh_adapter(); see sdk/bridge/README.md")
  endif()
  find_package(zenohc REQUIRED)
  list(APPEND _shidou_bridge_sources src/zenoh_real.cpp)
  set(SHIDOU_BRIDGE_WITH_ZENOH_C_BUILT ON)
endif()

add_library(shidou_bridge_core STATIC ${_shidou_bridge_sources})

target_include_directories(shidou_bridge_core
  PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/src")

target_link_libraries(shidou_bridge_core
  shidou_sdk
  shidou::compile_options
  Threads::Threads)

target_compile_definitions(shidou_bridge_core
  PUBLIC
    SHIDOU_BRIDGE_WITH_ROS2=$<IF:$<BOOL:${SHIDOU_BRIDGE_WITH_ROS2_BUILT}>,1,0>
    SHIDOU_BRIDGE_WITH_ZENOH_C=$<IF:$<BOOL:${SHIDOU_BRIDGE_WITH_ZENOH_C_BUILT}>,1,0>)

if(WIN32)
  target_link_libraries(shidou_bridge_core ws2_32)
endif()

if(SHIDOU_BRIDGE_WITH_ROS2)
  ament_target_dependencies(shidou_bridge_core
    rclcpp sensor_msgs nav_msgs geometry_msgs std_msgs std_srvs tf2_msgs
    control_msgs trajectory_msgs rclcpp_action rosidl_default_runtime)
  set_source_files_properties(src/ros2_real.cpp PROPERTIES
    COMPILE_OPTIONS "-Wno-error=deprecated-declarations;-Wno-error=unused-parameter")
endif()

if(SHIDOU_BRIDGE_WITH_ZENOH_C)
  target_link_libraries(shidou_bridge_core zenohc::zenohc)
endif()

if(WIN32)
  set(_shidou_bridge_runtime_dlls "")
  get_filename_component(_shidou_bridge_compiler_bin "${CMAKE_CXX_COMPILER}" DIRECTORY)
  foreach(_shidou_bridge_dll libgcc_s_seh-1.dll libstdc++-6.dll libwinpthread-1.dll)
    if(EXISTS "${_shidou_bridge_compiler_bin}/${_shidou_bridge_dll}")
      list(APPEND _shidou_bridge_runtime_dlls "${_shidou_bridge_compiler_bin}/${_shidou_bridge_dll}")
    endif()
  endforeach()
  if(DEFINED OPENSSL_INCLUDE_DIR AND NOT "${OPENSSL_INCLUDE_DIR}" STREQUAL "")
    get_filename_component(_shidou_bridge_openssl_prefix "${OPENSSL_INCLUDE_DIR}/.." ABSOLUTE)
    foreach(_shidou_bridge_dll libssl-3-x64.dll libcrypto-3-x64.dll)
      if(EXISTS "${_shidou_bridge_openssl_prefix}/bin/${_shidou_bridge_dll}")
        list(APPEND _shidou_bridge_runtime_dlls "${_shidou_bridge_openssl_prefix}/bin/${_shidou_bridge_dll}")
      endif()
    endforeach()
  endif()
endif()

function(shidou_bridge_stage_runtime target_name)
  if(WIN32 AND _shidou_bridge_runtime_dlls)
    add_custom_command(TARGET ${target_name} POST_BUILD
      COMMAND "${CMAKE_COMMAND}" -E copy_if_different
              ${_shidou_bridge_runtime_dlls}
              "$<TARGET_FILE_DIR:${target_name}>"
      COMMENT "Staging runtime libraries next to ${target_name}"
      VERBATIM)
  endif()
endfunction()

add_executable(shidou_bridge src/main.cpp)
target_link_libraries(shidou_bridge PRIVATE shidou_bridge_core)
set_target_properties(shidou_bridge PROPERTIES
  RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
shidou_bridge_stage_runtime(shidou_bridge)

if(NOT _shidou_bridge_standalone AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_bridge.cpp")
  add_executable(shidou_bridge_tests tests/test_bridge.cpp)
  target_link_libraries(shidou_bridge_tests PRIVATE shidou_bridge_core)
  set_target_properties(shidou_bridge_tests PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
  shidou_bridge_stage_runtime(shidou_bridge_tests)

  add_test(NAME shidou_bridge_cpp_unit COMMAND shidou_bridge_tests)
  set_tests_properties(shidou_bridge_cpp_unit PROPERTIES TIMEOUT 120 LABELS shidou_bridge)
endif()

if(SHIDOU_BRIDGE_WITH_ROS2)
  if(_shidou_bridge_standalone)
    install(TARGETS shidou_bridge
      DESTINATION lib/${PROJECT_NAME})
    install(DIRECTORY launch config
      DESTINATION share/${PROJECT_NAME})
    ament_package()
  endif()
endif()
