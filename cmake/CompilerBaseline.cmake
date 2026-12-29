include_guard(GLOBAL)

if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
  if(CMAKE_CXX_COMPILER_VERSION VERSION_LESS 12.2)
    message(FATAL_ERROR "GCC 12.2+ is required, found ${CMAKE_CXX_COMPILER_VERSION}")
  endif()
elseif(CMAKE_CXX_COMPILER_ID MATCHES "^(Clang|AppleClang)$")
  if(CMAKE_CXX_COMPILER_VERSION VERSION_LESS 16)
    message(FATAL_ERROR "Clang 16+ is required, found ${CMAKE_CXX_COMPILER_VERSION}")
  endif()
else()
  message(FATAL_ERROR "Unsupported C++ compiler: ${CMAKE_CXX_COMPILER_ID}")
endif()

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_compile_options(-Wall -Wextra -Werror)

add_library(shidou_compile_options INTERFACE)
target_compile_features(shidou_compile_options INTERFACE cxx_std_20)
add_library(shidou::compile_options ALIAS shidou_compile_options)

if(SHIDOU_TARGET_RK3576)
  add_compile_definitions(SHIDOU_TARGET_RK3576=1)

  include(CheckCXXSourceCompiles)

  set(_shidou_armv8_0_probe "
#if !defined(__aarch64__)
#error expected an aarch64 target
#endif
#if defined(__ARM_FEATURE_FP16_SCALAR_ARITHMETIC) || defined(__ARM_FEATURE_FP16_VECTOR_ARITHMETIC) || defined(__ARM_FEATURE_FP16_FML) || defined(__ARM_FEATURE_DOTPROD)
#error ARMv8.2 fp16/dotprod features are forbidden on RK3576
#endif
#if !defined(__ARM_FEATURE_CRC32)
#error the ARMv8.0-A CRC extension must be enabled
#endif
int main() { return 0; }
")

  unset(SHIDOU_ARMV8_0_ISA_OK CACHE)
  check_cxx_source_compiles("${_shidou_armv8_0_probe}" SHIDOU_ARMV8_0_ISA_OK)
  if(NOT SHIDOU_ARMV8_0_ISA_OK)
    message(FATAL_ERROR "ARMv8.0-A baseline violation: RK3576 requires CRC and forbids fp16/dotprod")
  endif()
endif()
