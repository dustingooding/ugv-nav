cmake_minimum_required(VERSION 3.25)

project(
  ugv_nav
  VERSION 0.1.0
  DESCRIPTION "Model-predictive control for Ackermann and skid-steer vehicles"
  LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(UGV_NAV_BUILD_TESTS "Build unit and closed-loop tests" ON)
option(UGV_NAV_BUILD_MUJOCO "Build the simulated bodies on the MuJoCo physics engine" OFF)
option(UGV_NAV_BUILD_QP_RECORDER "Build the recorder of the QPs of the MPC, with its tests. It needs the HDF5 C library" OFF)

include(cmake/Dependencies.cmake)

add_subdirectory(src)

if(UGV_NAV_BUILD_TESTS)
  enable_testing()
  add_subdirectory(tests)
endif()
