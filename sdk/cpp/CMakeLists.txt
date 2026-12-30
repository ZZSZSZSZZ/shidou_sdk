if(SHIDOU_TARGET_RK3576)
  message(STATUS "shidou_sdk C++ client SDK is host/off-board only; skipping on RK3576")
  return()
endif()

if(NOT TARGET shidou_spec)
  message(FATAL_ERROR "shidou_sdk C++ requires the shidou_spec target")
endif()

set(_shidou_openssl_roots "")
if(DEFINED ENV{SHIDOU_OPENSSL_ROOT} AND NOT "$ENV{SHIDOU_OPENSSL_ROOT}" STREQUAL "")
  list(APPEND _shidou_openssl_roots "$ENV{SHIDOU_OPENSSL_ROOT}")
endif()
if(DEFINED ENV{OPENSSL_DIR} AND NOT "$ENV{OPENSSL_DIR}" STREQUAL "")
  list(APPEND _shidou_openssl_roots "$ENV{OPENSSL_DIR}")
endif()
if(DEFINED ENV{OPENSSL_ROOT_DIR} AND NOT "$ENV{OPENSSL_ROOT_DIR}" STREQUAL "")
  list(APPEND _shidou_openssl_roots "$ENV{OPENSSL_ROOT_DIR}")
endif()
get_filename_component(_shidou_compiler_bin "${CMAKE_CXX_COMPILER}" DIRECTORY)
get_filename_component(_shidou_mingw_root "${_shidou_compiler_bin}/.." ABSOLUTE)
if(EXISTS "${_shidou_mingw_root}/opt/include/openssl/ssl.h")
  list(APPEND _shidou_openssl_roots "${_shidou_mingw_root}/opt")
endif()
if(EXISTS "${_shidou_mingw_root}/include/openssl/ssl.h")
  list(APPEND _shidou_openssl_roots "${_shidou_mingw_root}")
endif()

if(_shidou_openssl_roots AND NOT OPENSSL_ROOT_DIR)
  list(GET _shidou_openssl_roots 0 OPENSSL_ROOT_DIR)
endif()
foreach(_shidou_openssl_root IN LISTS _shidou_openssl_roots)
  list(APPEND CMAKE_PREFIX_PATH "${_shidou_openssl_root}")
endforeach()
find_package(OpenSSL REQUIRED COMPONENTS SSL Crypto)

add_library(shidou_sdk STATIC
  src/assets.cpp
  src/errors.cpp
  src/json.cpp
  src/mapping.cpp
  src/client.cpp
  src/robot.cpp
  src/tls.cpp
  src/transport.cpp
  include/shidou_sdk/assets.hpp
  include/shidou_sdk/errors.hpp
  include/shidou_sdk/json.hpp
  include/shidou_sdk/client.hpp
  include/shidou_sdk/pacer.hpp
  include/shidou_sdk/robot.hpp
  include/shidou_sdk/subscription.hpp
  include/shidou_sdk/transport.hpp)

target_include_directories(shidou_sdk
  PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/src")

target_link_libraries(shidou_sdk
  PUBLIC
    shidou::spec
    shidou::compile_options
  PRIVATE
    OpenSSL::SSL
    OpenSSL::Crypto)

if(WIN32)
  target_link_libraries(shidou_sdk PRIVATE ws2_32 crypt32 bcrypt)
endif()

if(WIN32)
  set(_shidou_openssl_runtime_dlls "")
  foreach(_shidou_runtime_dll libgcc_s_seh-1.dll libstdc++-6.dll libwinpthread-1.dll)
    if(EXISTS "${_shidou_compiler_bin}/${_shidou_runtime_dll}")
      list(APPEND _shidou_openssl_runtime_dlls "${_shidou_compiler_bin}/${_shidou_runtime_dll}")
    endif()
  endforeach()
  if(DEFINED OPENSSL_INCLUDE_DIR AND NOT "${OPENSSL_INCLUDE_DIR}" STREQUAL "")
    get_filename_component(_shidou_openssl_prefix "${OPENSSL_INCLUDE_DIR}/.." ABSOLUTE)
    foreach(_shidou_openssl_dll libssl-3-x64.dll libcrypto-3-x64.dll)
      if(EXISTS "${_shidou_openssl_prefix}/bin/${_shidou_openssl_dll}")
        list(APPEND _shidou_openssl_runtime_dlls "${_shidou_openssl_prefix}/bin/${_shidou_openssl_dll}")
      endif()
    endforeach()
  endif()
  if(NOT _shidou_openssl_runtime_dlls)
    get_target_property(_shidou_ssl_location OpenSSL::SSL IMPORTED_LOCATION)
    get_target_property(_shidou_crypto_location OpenSSL::Crypto IMPORTED_LOCATION)
    foreach(_shidou_candidate "${_shidou_ssl_location}" "${_shidou_crypto_location}")
      if(_shidou_candidate AND _shidou_candidate MATCHES "\\.dll$" AND EXISTS "${_shidou_candidate}")
        list(APPEND _shidou_openssl_runtime_dlls "${_shidou_candidate}")
      endif()
    endforeach()
  endif()
endif()

macro(shidou_sdk_copy_runtime_dlls target_name)
  if(WIN32 AND _shidou_openssl_runtime_dlls)
    add_custom_command(TARGET ${target_name} POST_BUILD
      COMMAND "${CMAKE_COMMAND}" -E copy_if_different
              ${_shidou_openssl_runtime_dlls}
              "$<TARGET_FILE_DIR:${target_name}>"
      COMMENT "Staging OpenSSL runtime next to ${target_name}"
      VERBATIM)
  endif()
endmacro()

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/driver/main.cpp")
  add_executable(shidou_sdk_cpp_driver driver/main.cpp)
  target_link_libraries(shidou_sdk_cpp_driver PRIVATE shidou_sdk)
  set_target_properties(shidou_sdk_cpp_driver PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
  shidou_sdk_copy_runtime_dlls(shidou_sdk_cpp_driver)
endif()

option(SHIDOU_SDK_BUILD_EXAMPLES "Build C++20 SDK examples" ON)
option(SHIDOU_SDK_BUILD_TESTS "Build C++20 SDK unit tests" ON)

if(SHIDOU_SDK_BUILD_EXAMPLES)
  foreach(_shidou_example 01_connect 02_query_state 03_capabilities 04_subscribe 05_assets 06_robot_motion 07_lease_actuators 08_cartesian_and_presets 09_gripper_lift_chassis 10_modes_and_recovery 11_impedance_and_servo 12_diagnostics_and_faults)
    set(_shidou_example_target "shidou_sdk_cpp_example_${_shidou_example}")
    add_executable(${_shidou_example_target} "examples/${_shidou_example}.cpp")
    target_link_libraries(${_shidou_example_target} PRIVATE shidou_sdk)
    set_target_properties(${_shidou_example_target} PROPERTIES
      RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
    shidou_sdk_copy_runtime_dlls(${_shidou_example_target})
  endforeach()
endif()

if(SHIDOU_SDK_BUILD_TESTS)
  add_executable(shidou_sdk_cpp_tests tests/test_sdk.cpp)
  target_link_libraries(shidou_sdk_cpp_tests PRIVATE shidou_sdk)
  target_include_directories(shidou_sdk_cpp_tests PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src")
  set_target_properties(shidou_sdk_cpp_tests PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
  shidou_sdk_copy_runtime_dlls(shidou_sdk_cpp_tests)

  add_test(NAME shidou_sdk_cpp_unit COMMAND shidou_sdk_cpp_tests)
  set_tests_properties(shidou_sdk_cpp_unit PROPERTIES TIMEOUT 120)
endif()
