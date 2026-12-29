cmake_minimum_required(VERSION 3.25)

project(shidou_sdk VERSION 4.0.0 LANGUAGES CXX)

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")

include(CompilerBaseline)

enable_testing()

add_subdirectory(spec)
add_subdirectory(sdk)
