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
  test_track_speed_drive.cpp
  test_app_settings.cpp
  test_track_grip_calibration.cpp
  test_terrain_aware_model.cpp
  test_ackermann_model.cpp
  test_skid_steer_model.cpp
  test_ackermann_plant.cpp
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
  test_guidance_runner.cpp
  test_waypoint_input.cpp
  test_elevation_input.cpp
  test_simulation_timing.cpp
  test_closed_loop.cpp)
target_link_libraries(controller_tests PRIVATE control::control app::support Catch2::Catch2WithMain)
catch_discover_tests(controller_tests)

# Headless sweep over every vehicle, scenario, terrain and surface (label "sweep", run by the sweep test presets). A
# combination expected to pass must have its route judged traversable and complete its mission; one expected
# impassable must have its route judged so by the planner, after a short drive. One marginal is run to its end
# without judging how it ends.
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS sweep_expectations.txt)
file(STRINGS sweep_expectations.txt sweep_lines REGEX "^[a-z]")
foreach(line IN LISTS sweep_lines)
  separate_arguments(fields UNIX_COMMAND "${line}")
  list(GET fields 0 vehicle)
  list(GET fields 1 scenario)
  list(GET fields 2 terrain)
  list(GET fields 3 surface)
  list(GET fields 4 expectation)
  set(name "sweep: ${vehicle} ${scenario} ${terrain} ${surface}")
  set(arguments --headless --vehicle ${vehicle} --scenario ${scenario} --terrain ${terrain} --surface ${surface})
  if(expectation STREQUAL "pass")
    add_test(NAME "${name}" COMMAND vehicle_sim ${arguments})
    set_tests_properties("${name}" PROPERTIES PASS_REGULAR_EXPRESSION "-> PASS" FAIL_REGULAR_EXPRESSION "route: impassable")
  elseif(expectation STREQUAL "impassable")
    add_test(NAME "${name}" COMMAND vehicle_sim ${arguments} --duration 5)
    set_tests_properties("${name}" PROPERTIES PASS_REGULAR_EXPRESSION "route: impassable")
  elseif(expectation STREQUAL "marginal")
    add_test(NAME "${name}" COMMAND vehicle_sim ${arguments})
    set_tests_properties("${name}" PROPERTIES PASS_REGULAR_EXPRESSION "-> (PASS|FAIL)")
  else()
    message(FATAL_ERROR "sweep_expectations.txt: unknown expectation '${expectation}' in '${line}'")
  endif()
  set_tests_properties("${name}" PROPERTIES LABELS sweep)
endforeach()
