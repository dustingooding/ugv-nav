# add_drive_test(<group> <vehicle> <name> PASSES <regex> [FAILS <regex>...] [PLANT <plant>] [OBJECTIVE <objective>]
#                [LABELS <label>...] ARGUMENTS <argument>...)
#
# Adds the test "<group>: <vehicle> <name>": a headless drive of vehicle_sim, which passes when its output matches PASSES
# and no regex of FAILS. A vehicle named <vehicle>_guided drives behind its autopilot (--drive guided). With PLANT, the
# name ends with "on <plant>".
#
# The labels of the test are the vehicle, the plant (built_in, the default, or mujoco), the objective (by default the
# group) and LABELS. So "ctest -L f150 -L mujoco" runs the drives of the F-150 on MuJoCo.
function(add_drive_test group vehicle name)
  cmake_parse_arguments(PARSE_ARGV 3 DRIVE "" "PASSES;PLANT;OBJECTIVE" "FAILS;LABELS;ARGUMENTS")
  set(test "${group}: ${vehicle} ${name}")
  if(DRIVE_PLANT)
    string(APPEND test " on ${DRIVE_PLANT}")
  endif()
  if(DRIVE_UNPARSED_ARGUMENTS)
    message(FATAL_ERROR "add_drive_test: '${test}' has unknown arguments: ${DRIVE_UNPARSED_ARGUMENTS}")
  endif()
  if(NOT DRIVE_PASSES)
    message(FATAL_ERROR "add_drive_test: '${test}' needs PASSES")
  endif()

  set(vehicle_label ${vehicle})
  set(vehicle_arguments --vehicle ${vehicle})
  if(vehicle MATCHES "^(.+)_guided$")
    set(vehicle_label ${CMAKE_MATCH_1})
    set(vehicle_arguments --vehicle ${vehicle_label} --drive guided)
  endif()

  set(plant built_in)
  set(plant_arguments "")
  if(DRIVE_PLANT)
    set(plant ${DRIVE_PLANT})
    set(plant_arguments --plant ${plant})
  endif()

  set(objective ${group})
  if(DRIVE_OBJECTIVE)
    set(objective ${DRIVE_OBJECTIVE})
  endif()

  add_test(NAME "${test}"
    COMMAND vehicle_sim --headless ${vehicle_arguments} ${plant_arguments} ${DRIVE_ARGUMENTS})
  set(labels ${vehicle_label} ${plant} ${objective} ${DRIVE_LABELS})
  set_tests_properties("${test}" PROPERTIES PASS_REGULAR_EXPRESSION "${DRIVE_PASSES}" LABELS "${labels}")
  if(DRIVE_FAILS)
    set_tests_properties("${test}" PROPERTIES FAIL_REGULAR_EXPRESSION "${DRIVE_FAILS}")
  endif()
endfunction()
