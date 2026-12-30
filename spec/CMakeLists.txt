if(DEFINED ENV{SHIDOU_PYTHON} AND NOT "$ENV{SHIDOU_PYTHON}" STREQUAL "")
  set(Python3_EXECUTABLE "$ENV{SHIDOU_PYTHON}")
endif()
find_package(Python3 REQUIRED COMPONENTS Interpreter)

execute_process(
  COMMAND "${Python3_EXECUTABLE}" -c "import yaml"
  RESULT_VARIABLE _shidou_yaml_probe
  OUTPUT_QUIET
  ERROR_QUIET
)
if(NOT _shidou_yaml_probe EQUAL 0)
  message(FATAL_ERROR
    "PyYAML is required to generate shidou_spec C++ contracts; "
    "install PyYAML or point Python3_EXECUTABLE at an interpreter that provides it")
endif()

file(GLOB _shidou_spec_proto_files CONFIGURE_DEPENDS
  "${CMAKE_CURRENT_SOURCE_DIR}/proto/shidou/v1/*.proto")
file(GLOB _shidou_spec_registry_files CONFIGURE_DEPENDS
  "${CMAKE_CURRENT_SOURCE_DIR}/registry/*.yaml")
file(GLOB _shidou_spec_script_files CONFIGURE_DEPENDS
  "${CMAKE_CURRENT_SOURCE_DIR}/scripts/*.py")
list(SORT _shidou_spec_proto_files)
list(SORT _shidou_spec_registry_files)
list(SORT _shidou_spec_script_files)

set(_shidou_spec_generated_dir "${CMAKE_CURRENT_BINARY_DIR}/generated")
set(_shidou_spec_generated_include_dir
  "${_shidou_spec_generated_dir}/cpp/include/shidou/spec")

set(_shidou_spec_generated_headers
  "${_shidou_spec_generated_include_dir}/fault_codes.hpp"
  "${_shidou_spec_generated_include_dir}/messages.hpp"
  "${_shidou_spec_generated_include_dir}/registry.hpp"
  "${_shidou_spec_generated_include_dir}/schema_hash.hpp"
  "${_shidou_spec_generated_include_dir}/shidou_spec.hpp"
  "${_shidou_spec_generated_include_dir}/wire.hpp")
set(_shidou_spec_generated_sources
  "${_shidou_spec_generated_dir}/cpp/src/fault_codes.cpp"
  "${_shidou_spec_generated_dir}/cpp/src/messages.cpp"
  "${_shidou_spec_generated_dir}/cpp/src/wire.cpp")

add_custom_command(
  OUTPUT ${_shidou_spec_generated_headers} ${_shidou_spec_generated_sources}
  COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/scripts/gen_contracts.py"
          --root "${CMAKE_CURRENT_SOURCE_DIR}"
          --out "${_shidou_spec_generated_dir}"
          --lang cpp
  DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/VERSION"
    ${_shidou_spec_proto_files}
    ${_shidou_spec_registry_files}
    ${_shidou_spec_script_files}
  WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
  COMMENT "Generating shidou_spec C++ contract bindings"
  VERBATIM)

add_library(shidou_spec STATIC
  ${_shidou_spec_generated_sources}
  ${_shidou_spec_generated_headers})
add_library(shidou::spec ALIAS shidou_spec)

target_include_directories(shidou_spec
  PUBLIC
    "$<BUILD_INTERFACE:${_shidou_spec_generated_dir}/cpp/include>")
target_link_libraries(shidou_spec PUBLIC shidou::compile_options)
