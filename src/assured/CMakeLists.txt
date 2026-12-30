# The proven parts of the vehicle software, in SPARK. gprbuild makes the static library, and the C++ header wraps its C
# interface. docs/development.md tells how to install the Ada tools.
set(ada_tools_hint $ENV{HOME}/.alire/bin)
find_program(GPRBUILD_EXECUTABLE gprbuild HINTS ${ada_tools_hint})
if(NOT GPRBUILD_EXECUTABLE)
  message(FATAL_ERROR
    "gprbuild is not in ${ada_tools_hint} or on the PATH. It builds the proven parts of the vehicle software.\n"
    "Install the Ada tools (docs/development.md, \"Ada tools\").")
endif()

# gprbuild takes the GNAT compiler from the PATH. The installation also has a gcc and a g++, so only this command gets it.
cmake_path(GET GPRBUILD_EXECUTABLE PARENT_PATH ada_tools_dir)
set(with_ada_tools ${CMAKE_COMMAND} -E env --modify PATH=path_list_prepend:${ada_tools_dir})

set(library_file ${CMAKE_CURRENT_BINARY_DIR}/lib/libassured.a)

add_custom_command(
  OUTPUT ${library_file}
  COMMAND ${with_ada_tools} ${GPRBUILD_EXECUTABLE} -q -p -P ${CMAKE_CURRENT_SOURCE_DIR}/assured.gpr
          -XASSURED_BUILD_DIR=${CMAKE_CURRENT_BINARY_DIR}
  DEPENDS assured.gpr assured.adc assured.ads assured-bounded_value.ads assured-bounded_value.adb
          assured-command_gate.ads assured-command_gate.adb
          assured-direct_gate.ads assured-direct_gate.adb
          assured-magnitudes.ads assured-clock.ads assured-flags.ads assured-estimates.ads
          assured-estimate_switch.ads assured-estimate_switch.adb
          assured-estimate_monitor.ads assured-estimate_monitor.adb
          assured-emergency_stop.ads assured-emergency_stop.adb
  COMMENT "Building the Ada library assured"
  VERBATIM)
add_custom_target(assured_library DEPENDS ${library_file})

add_library(assured::assured STATIC IMPORTED GLOBAL)
set_target_properties(assured::assured PROPERTIES
  IMPORTED_LOCATION ${library_file}
  INTERFACE_INCLUDE_DIRECTORIES ${CMAKE_CURRENT_SOURCE_DIR}/include)
add_dependencies(assured::assured assured_library)
