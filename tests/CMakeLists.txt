include(Catch)

add_executable(
  controller_tests
  test_angles.cpp
  test_geodesy.cpp
  test_terrain.cpp
  test_height_grid.cpp
  test_terrain_gravity.cpp
  test_surface.cpp
  test_vehicle_body.cpp
  test_drivetrain.cpp
  test_chassis.cpp
  test_track_grip.cpp
  test_guided_drive.cpp
  test_track_speed_drive.cpp
  test_app_settings.cpp
  test_track_grip_calibration.cpp
  test_terrain_aware_model.cpp
  test_ackermann_model.cpp
  test_skid_steer_model.cpp
  test_ackermann_plant.cpp
  test_autopilot_plant.cpp
  test_x_maxx_defaults.cpp
  test_mavlink_codec.cpp
  test_mavlink_telemetry.cpp
  test_skid_steer_plant.cpp
  test_path.cpp
  test_dubins.cpp
  test_speed_profile.cpp
  test_qp_solver.cpp
  test_reference.cpp
  test_disturbance_estimator.cpp
  test_turn_response.cpp
  test_impasse_monitor.cpp
  test_recovery_governor.cpp
  test_grip_estimator.cpp
  test_surface_contact.cpp
  test_wheeled_body.cpp
  test_imu_mount.cpp
  test_mpc_controller.cpp
  test_waypoint_mission.cpp
  test_waypoint_input.cpp
  test_elevation_input.cpp
  test_simulation_timing.cpp
  test_closed_loop.cpp)
target_link_libraries(controller_tests PRIVATE control::control sim::simulation mavlink_link::link app::support
  Catch2::Catch2WithMain)
catch_discover_tests(controller_tests)

# Guidance runs on the vehicle: its tests link only the control library, with no simulation.
add_executable(guidance_tests test_guidance_runner.cpp)
target_link_libraries(guidance_tests PRIVATE control::control Catch2::Catch2WithMain)
catch_discover_tests(guidance_tests)
add_test(NAME "build: the control library has no simulation symbols"
  COMMAND ${CMAKE_COMMAND} -D NM=${CMAKE_NM} -D LIBRARY=$<TARGET_FILE:vehicle_control>
          -P ${CMAKE_CURRENT_SOURCE_DIR}/check_no_simulation_symbols.cmake)

# Headless command line: the timing flags set the control rate and the two delays, and the report states the timing
# that ran.
add_test(NAME "headless: timing flags"
  COMMAND vehicle_sim --headless --control-rate 200 --sensing-delay 0.005 --actuation-delay 0.0125 --duration 1)
set_tests_properties("headless: timing flags" PROPERTIES
  PASS_REGULAR_EXPRESSION
  "timing: control 200\\.0 Hz, physics step 2\\.500 ms, sensing delay 5\\.0 ms, actuation delay 12\\.5 ms")
add_test(NAME "headless: refuses a negative sensing delay" COMMAND vehicle_sim --headless --sensing-delay -0.01)
set_tests_properties("headless: refuses a negative sensing delay" PROPERTIES WILL_FAIL TRUE)
add_test(NAME "headless: writes a summary of the run"
  COMMAND ${CMAKE_COMMAND} -D VEHICLE_SIM=$<TARGET_FILE:vehicle_sim> -D OUTPUT=${CMAKE_CURRENT_BINARY_DIR}/summary_check.csv
          -P ${CMAKE_CURRENT_SOURCE_DIR}/check_summary.cmake)
add_test(NAME "headless: drives an Ackermann vehicle behind an autopilot in guided mode"
  COMMAND vehicle_sim --headless --vehicle ackermann --drive guided --duration 1)
set_tests_properties("headless: drives an Ackermann vehicle behind an autopilot in guided mode" PROPERTIES
  PASS_REGULAR_EXPRESSION "vehicle: ackermann_guided")
add_test(NAME "headless: refuses guided mode for a skid-steer" COMMAND vehicle_sim --headless --vehicle skid_steer
  --drive guided --duration 1)
set_tests_properties("headless: refuses guided mode for a skid-steer" PROPERTIES WILL_FAIL TRUE)
add_test(NAME "headless: drives the X-Maxx" COMMAND vehicle_sim --headless --vehicle x_maxx --duration 1)
set_tests_properties("headless: drives the X-Maxx" PROPERTIES PASS_REGULAR_EXPRESSION "vehicle: x_maxx")
add_test(NAME "headless: drives the X-Maxx behind an autopilot in guided mode"
  COMMAND vehicle_sim --headless --vehicle x_maxx --drive guided --duration 1)
set_tests_properties("headless: drives the X-Maxx behind an autopilot in guided mode" PROPERTIES
  PASS_REGULAR_EXPRESSION "vehicle: x_maxx_guided")
add_test(NAME "headless: refuses a control rate that is not positive" COMMAND vehicle_sim --headless --control-rate 0)
set_tests_properties("headless: refuses a control rate that is not positive" PROPERTIES WILL_FAIL TRUE)

# Headless sweep over every vehicle, scenario, terrain and surface (label "sweep", run by the sweep test presets). A
# combination expected to pass must have its route judged traversable and complete its mission; one expected
# impassable must have its route judged so by the planner, after a short drive. One marginal is run to its end
# without judging how it ends. The guided sweep runs the Ackermann combinations behind an ArduRover autopilot (label
# "guided", run by the guided test preset). A vehicle named ackermann_guided runs with --vehicle ackermann --drive
# guided.
function(add_sweep_tests expectations label)
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${expectations})
  file(STRINGS ${expectations} sweep_lines REGEX "^[a-z]")
  foreach(line IN LISTS sweep_lines)
    separate_arguments(fields UNIX_COMMAND "${line}")
    list(GET fields 0 vehicle)
    list(GET fields 1 scenario)
    list(GET fields 2 terrain)
    list(GET fields 3 surface)
    list(GET fields 4 expectation)
    set(name "${label}: ${vehicle} ${scenario} ${terrain} ${surface}")
    if(vehicle MATCHES "^(.+)_guided$")
      set(vehicle_arguments --vehicle ${CMAKE_MATCH_1} --drive guided)
    else()
      set(vehicle_arguments --vehicle ${vehicle})
    endif()
    set(arguments --headless ${vehicle_arguments} --scenario ${scenario} --terrain ${terrain} --surface ${surface})
    if(expectation STREQUAL "pass")
      add_test(NAME "${name}" COMMAND vehicle_sim ${arguments})
      set_tests_properties("${name}" PROPERTIES PASS_REGULAR_EXPRESSION "-> PASS" FAIL_REGULAR_EXPRESSION
                                                "route: impassable")
    elseif(expectation STREQUAL "impassable")
      add_test(NAME "${name}" COMMAND vehicle_sim ${arguments} --duration 5)
      set_tests_properties("${name}" PROPERTIES PASS_REGULAR_EXPRESSION "route: impassable")
    elseif(expectation STREQUAL "marginal")
      add_test(NAME "${name}" COMMAND vehicle_sim ${arguments})
      set_tests_properties("${name}" PROPERTIES PASS_REGULAR_EXPRESSION "-> (PASS|FAIL)")
    else()
      message(FATAL_ERROR "${expectations}: unknown expectation '${expectation}' in '${line}'")
    endif()
    set_tests_properties("${name}" PROPERTIES LABELS ${label})
  endforeach()
endfunction()
add_sweep_tests(sweep_expectations.txt sweep)
add_sweep_tests(guided_expectations.txt guided)

# Timing sweep: runs of the headless sweep at other control rates and with an actuation delay (label "timing", run by
# the timing test preset). A combination expected to pass must complete its mission. Each run writes a summary row to
# timing/, and the timing_table target collects the rows into timing_table.md.
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS timing_expectations.txt)
set(timing_dir "${CMAKE_CURRENT_BINARY_DIR}/timing")
file(MAKE_DIRECTORY "${timing_dir}")
file(STRINGS timing_expectations.txt timing_lines REGEX "^[a-z]")
foreach(line IN LISTS timing_lines)
  separate_arguments(fields UNIX_COMMAND "${line}")
  list(GET fields 0 vehicle)
  list(GET fields 1 scenario)
  list(GET fields 2 terrain)
  list(GET fields 3 surface)
  list(GET fields 4 rate)
  list(GET fields 5 delay)
  list(GET fields 6 expectation)
  set(name "timing: ${vehicle} ${scenario} ${terrain} ${surface} ${rate} Hz ${delay} s")
  set(summary "${timing_dir}/${vehicle}_${scenario}_${terrain}_${surface}_${rate}hz_${delay}s.csv")
  add_test(NAME "${name}"
    COMMAND vehicle_sim --headless --vehicle ${vehicle} --scenario ${scenario} --terrain ${terrain} --surface ${surface}
            --control-rate ${rate} --actuation-delay ${delay} --summary ${summary})
  if(expectation STREQUAL "pass")
    set_tests_properties("${name}" PROPERTIES PASS_REGULAR_EXPRESSION "-> PASS" FAIL_REGULAR_EXPRESSION "route: impassable")
  elseif(expectation STREQUAL "marginal")
    set_tests_properties("${name}" PROPERTIES PASS_REGULAR_EXPRESSION "-> (PASS|FAIL)")
  else()
    message(FATAL_ERROR "timing_expectations.txt: unknown expectation '${expectation}' in '${line}'")
  endif()
  set_tests_properties("${name}" PROPERTIES LABELS timing TIMEOUT 1800 COST ${rate})
endforeach()
add_custom_target(timing_table
  COMMAND ${CMAKE_COMMAND} -D SUMMARY_DIR=${timing_dir} -D OUTPUT=${CMAKE_CURRENT_BINARY_DIR}/timing_table.md
          -P ${PROJECT_SOURCE_DIR}/cmake/timing_table.cmake
  COMMENT "Collecting the timing sweep summaries into timing_table.md"
  VERBATIM)
