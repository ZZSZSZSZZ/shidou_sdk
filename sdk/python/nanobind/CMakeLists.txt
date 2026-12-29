cmake_minimum_required(VERSION 3.25)

project(shidou_sdk_native LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
# Static spec and C++ SDK targets are linked into the shared _native module.
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

find_package(Python 3.10 REQUIRED COMPONENTS Interpreter Development.Module)

execute_process(
  COMMAND "${Python_EXECUTABLE}" -m nanobind --cmake_dir
  OUTPUT_VARIABLE _shidou_nanobind_cmake_dir
  OUTPUT_STRIP_TRAILING_WHITESPACE
  RESULT_VARIABLE _shidou_nanobind_result)
if(NOT _shidou_nanobind_result EQUAL 0)
  message(FATAL_ERROR "nanobind 2.x is required: python -m pip install 'nanobind>=2.0'")
endif()
find_package(nanobind CONFIG REQUIRED HINTS "${_shidou_nanobind_cmake_dir}")

set(SHIDOU_SPEC_DIR "" CACHE PATH "Path to the spec/ directory")
set(SHIDOU_CPP_SDK_DIR "" CACHE PATH "Path to the sdk/cpp directory")
set(SHIDOU_NATIVE_OUTPUT_DIR "" CACHE PATH "Directory that receives the compiled _native module")

if(NOT SHIDOU_SPEC_DIR)
  if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../../../spec/CMakeLists.txt")
    set(SHIDOU_SPEC_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../../spec")
  elseif(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../../spec/CMakeLists.txt")
    set(SHIDOU_SPEC_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../spec")
  else()
    message(FATAL_ERROR "Cannot locate spec/CMakeLists.txt; pass -DSHIDOU_SPEC_DIR=...")
  endif()
endif()

if(NOT SHIDOU_CPP_SDK_DIR)
  if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../../cpp/CMakeLists.txt")
    set(SHIDOU_CPP_SDK_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../cpp")
  elseif(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../cpp/CMakeLists.txt")
    set(SHIDOU_CPP_SDK_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../cpp")
  else()
    message(FATAL_ERROR "Cannot locate sdk/cpp/CMakeLists.txt; pass -DSHIDOU_CPP_SDK_DIR=...")
  endif()
endif()

if(NOT SHIDOU_NATIVE_OUTPUT_DIR)
  set(SHIDOU_NATIVE_OUTPUT_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../shidou_sdk")
endif()

if(NOT TARGET shidou::compile_options)
  add_library(shidou_compile_options INTERFACE)
  target_compile_features(shidou_compile_options INTERFACE cxx_std_20)
  if(CMAKE_CXX_COMPILER_ID MATCHES "^(GNU|Clang|AppleClang)$")
    target_compile_options(shidou_compile_options INTERFACE -Wall -Wextra -Werror)
  endif()
  add_library(shidou::compile_options ALIAS shidou_compile_options)
endif()

add_subdirectory("${SHIDOU_SPEC_DIR}" "${CMAKE_BINARY_DIR}/shidou_spec_build")
add_subdirectory("${SHIDOU_CPP_SDK_DIR}" "${CMAKE_BINARY_DIR}/shidou_cpp_build" EXCLUDE_FROM_ALL)

nanobind_add_module(_native NB_STATIC src/native_module.cpp)
target_link_libraries(_native PRIVATE shidou_sdk)

if(WIN32)
  set_target_properties(_native PROPERTIES
    LIBRARY_OUTPUT_DIRECTORY "${SHIDOU_NATIVE_OUTPUT_DIR}"
    RUNTIME_OUTPUT_DIRECTORY "${SHIDOU_NATIVE_OUTPUT_DIR}"
    PREFIX "")
  get_filename_component(_shidou_cxx_bin "${CMAKE_CXX_COMPILER}" DIRECTORY)
  set(_shidou_native_runtime_dlls "")
  foreach(_shidou_runtime_dll libgcc_s_seh-1.dll libstdc++-6.dll libwinpthread-1.dll)
    if(EXISTS "${_shidou_cxx_bin}/${_shidou_runtime_dll}")
      list(APPEND _shidou_native_runtime_dlls "${_shidou_cxx_bin}/${_shidou_runtime_dll}")
    endif()
  endforeach()
  if(DEFINED OPENSSL_INCLUDE_DIR AND NOT "${OPENSSL_INCLUDE_DIR}" STREQUAL "")
    get_filename_component(_shidou_openssl_prefix "${OPENSSL_INCLUDE_DIR}/.." ABSOLUTE)
    foreach(_shidou_openssl_dll libssl-3-x64.dll libcrypto-3-x64.dll)
      if(EXISTS "${_shidou_openssl_prefix}/bin/${_shidou_openssl_dll}")
        list(APPEND _shidou_native_runtime_dlls "${_shidou_openssl_prefix}/bin/${_shidou_openssl_dll}")
      endif()
    endforeach()
  endif()
  if(_shidou_native_runtime_dlls)
    add_custom_command(TARGET _native POST_BUILD
      COMMAND "${CMAKE_COMMAND}" -E copy_if_different ${_shidou_native_runtime_dlls}
              "$<TARGET_FILE_DIR:_native>"
      COMMENT "Staging OpenSSL runtime next to _native"
      VERBATIM)
  endif()
else()
  set_target_properties(_native PROPERTIES
    LIBRARY_OUTPUT_DIRECTORY "${SHIDOU_NATIVE_OUTPUT_DIR}"
    BUILD_RPATH "$ORIGIN")
endif()
