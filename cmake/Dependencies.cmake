include(FetchContent)

set(FETCHCONTENT_QUIET ON)

FetchContent_Declare(
  Eigen3
  URL https://gitlab.com/libeigen/eigen/-/archive/3.4.0/eigen-3.4.0.tar.gz
  DOWNLOAD_EXTRACT_TIMESTAMP TRUE
  SOURCE_SUBDIR do-not-configure)
FetchContent_MakeAvailable(Eigen3)
add_library(eigen_headers INTERFACE)
target_include_directories(eigen_headers SYSTEM INTERFACE ${eigen3_SOURCE_DIR})
add_library(Eigen3::Eigen ALIAS eigen_headers)

# DAQP v0.12.1, pinned to its commit: qp_solver.cpp uses the internal interface of its solver core, which can change in each
# version. The core is three files. It allocates no memory and calls no library.
# It builds without the relaxed floating-point flags that the build of DAQP sets by default (FASTER_MATH), so that the
# results do not depend on how a compiler orders a sum.
FetchContent_Declare(
  daqp
  URL https://github.com/darnstrom/daqp/archive/08b456a40387969999c977dc51a6b4cbf4569deb.tar.gz
  URL_HASH SHA256=d44438955120d0e1a2694e333bc97b75fbb9c1bfb1418a91e4c4648b0b6c9790
  DOWNLOAD_EXTRACT_TIMESTAMP TRUE
  SOURCE_SUBDIR do-not-configure)
FetchContent_MakeAvailable(daqp)
add_library(daqp_core STATIC ${daqp_SOURCE_DIR}/src/daqp.c ${daqp_SOURCE_DIR}/src/auxiliary.c
                             ${daqp_SOURCE_DIR}/src/factorization.c)
target_include_directories(daqp_core SYSTEM PUBLIC ${daqp_SOURCE_DIR}/include)
add_library(daqp::core ALIAS daqp_core)

# merit v0.1.0: a proven checker of the solutions of a QP, in Ada/SPARK, pinned to its commit. Its build calls the Ada tools
# (docs/development.md, "Ada tools").
FetchContent_Declare(
  merit
  URL https://github.com/dustingooding/merit/archive/b48d403e4ebc231dac2d396217e8a6fd58366500.tar.gz
  URL_HASH SHA256=1c70f4bb9ea1f694857918dc6b621e8b0d7710564759d82c8f3f37d3ced4dbc0
  DOWNLOAD_EXTRACT_TIMESTAMP TRUE)
FetchContent_MakeAvailable(merit)

FetchContent_Declare(
  nlohmann_json
  URL https://github.com/nlohmann/json/releases/download/v3.11.3/json.tar.xz
  DOWNLOAD_EXTRACT_TIMESTAMP TRUE)
FetchContent_MakeAvailable(nlohmann_json)

set(HTTPLIB_USE_OPENSSL_IF_AVAILABLE OFF CACHE BOOL "" FORCE)
set(HTTPLIB_USE_ZLIB_IF_AVAILABLE OFF CACHE BOOL "" FORCE)
set(HTTPLIB_USE_BROTLI_IF_AVAILABLE OFF CACHE BOOL "" FORCE)
set(HTTPLIB_USE_ZSTD_IF_AVAILABLE OFF CACHE BOOL "" FORCE)
FetchContent_Declare(
  httplib
  URL https://github.com/yhirose/cpp-httplib/archive/refs/tags/v0.18.3.tar.gz
  DOWNLOAD_EXTRACT_TIMESTAMP TRUE)
FetchContent_MakeAvailable(httplib)

# MAVLink v2, the generated C headers (header-only). The ardupilotmega dialect includes the common messages.
FetchContent_Declare(
  mavlink
  URL https://github.com/mavlink/c_library_v2/archive/02611a3425372d1e52b6de2b51036048ea3d6ec1.tar.gz
  DOWNLOAD_EXTRACT_TIMESTAMP TRUE
  SOURCE_SUBDIR do-not-configure)
FetchContent_MakeAvailable(mavlink)
add_library(mavlink_headers INTERFACE)
target_include_directories(mavlink_headers SYSTEM INTERFACE ${mavlink_SOURCE_DIR})
add_library(mavlink::headers ALIAS mavlink_headers)

if(UGV_NAV_BUILD_TESTS)
  # Only the tests use OSQP: it solves the reference of the QP of the MPC.
  set(OSQP_BUILD_SHARED_LIB OFF CACHE BOOL "" FORCE)
  set(OSQP_BUILD_DEMO_EXE OFF CACHE BOOL "" FORCE)
  set(OSQP_BUILD_UNITTESTS OFF CACHE BOOL "" FORCE)
  set(OSQP_ENABLE_INTERRUPT OFF CACHE BOOL "" FORCE)
  FetchContent_Declare(
    osqp
    GIT_REPOSITORY https://github.com/osqp/osqp.git
    GIT_TAG v1.0.0
    GIT_SHALLOW TRUE)
  FetchContent_MakeAvailable(osqp)

  FetchContent_Declare(
    Catch2
    URL https://github.com/catchorg/Catch2/archive/refs/tags/v3.7.1.tar.gz
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE)
  FetchContent_MakeAvailable(Catch2)
  list(APPEND CMAKE_MODULE_PATH ${catch2_SOURCE_DIR}/extras)
endif()

if(NOT (CMAKE_SYSTEM_NAME STREQUAL "Linux" AND CMAKE_SYSTEM_PROCESSOR STREQUAL "x86_64"))
  message(FATAL_ERROR "The simulation needs Linux on x86_64: the pinned MuJoCo binary is for it")
endif()
set(MUJOCO_VERSION 4.2.0)
# The released binary. The archive also holds samples and CMake files, which the build does not use.
FetchContent_Declare(
  mujoco
  URL https://github.com/google-deepmind/mujoco/releases/download/${MUJOCO_VERSION}/mujoco-${MUJOCO_VERSION}-linux-x86_64.tar.gz
  URL_HASH SHA256=dcee29be206ff8a6505e976c92276943eefc5b7dc74a5ff3cd2522ef03df3152
  DOWNLOAD_EXTRACT_TIMESTAMP TRUE
  SOURCE_SUBDIR do-not-configure)
FetchContent_MakeAvailable(mujoco)
# Programs load the library from here, so a packed build runs without _deps.
set(MUJOCO_LIBRARY ${PROJECT_BINARY_DIR}/lib/libmujoco.so.${MUJOCO_VERSION})
configure_file(${mujoco_SOURCE_DIR}/lib/libmujoco.so.${MUJOCO_VERSION} ${MUJOCO_LIBRARY} COPYONLY)
add_library(mujoco::mujoco SHARED IMPORTED GLOBAL)
set_target_properties(
  mujoco::mujoco
  PROPERTIES IMPORTED_LOCATION ${MUJOCO_LIBRARY}
             IMPORTED_SONAME libmujoco.so.${MUJOCO_VERSION}
             INTERFACE_INCLUDE_DIRECTORIES ${mujoco_SOURCE_DIR}/include)
