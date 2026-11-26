cmake_minimum_required(VERSION 3.25)

project(
  vehicle_controller
  VERSION 0.1.0
  DESCRIPTION "Model-predictive control for Ackermann and skid-steer vehicles"
  LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(CONTROLLER_BUILD_TESTS "Build unit and closed-loop tests" ON)

include(cmake/Dependencies.cmake)

add_subdirectory(src)

if(CONTROLLER_BUILD_TESTS)
  enable_testing()
  add_subdirectory(tests)
endif()
