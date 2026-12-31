include(Catch)

add_executable(
  controller_tests
  test_angles.cpp
  test_geodesy.cpp
  test_terrain.cpp
  test_escarpment.cpp
  test_height_grid.cpp
  test_terrain_gravity.cpp
  test_surface.cpp
  test_vehicle_body.cpp
  test_drivetrain.cpp
  test_chassis.cpp
  test_side_grip.cpp
  test_guided_drive.cpp
  test_side_speed_drive.cpp
  test_app_settings.cpp
  test_batch_runner.cpp
  test_sensor_switches.cpp
  test_estimate_switch.cpp
  test_teleport.cpp
  test_elevation_extension.cpp
  test_configuration.cpp
  test_side_grip_calibration.cpp
  test_terrain_aware_model.cpp
  test_ackermann_model.cpp
  test_skid_steer_model.cpp
  test_ackermann_plant.cpp
  test_autopilot_plant.cpp
  test_x_maxx_defaults.cpp
  test_vehicle_outlines.cpp
  test_planner_map.cpp
  test_route_shaping.cpp
  test_mavlink_codec.cpp
  test_mavlink_telemetry.cpp
  test_autopilot_clock.cpp
  test_autopilot_estimate.cpp
  test_skid_steer_plant.cpp
  test_path.cpp
  test_path_shift.cpp
  test_dubins.cpp
  test_speed_profile.cpp
  test_reference.cpp
  test_disturbance_estimator.cpp
  test_turn_response.cpp
  test_impasse_monitor.cpp
  test_recovery_governor.cpp
  test_grip_estimator.cpp
  test_surface_contact.cpp
  test_wheeled_body.cpp
  test_imu_mount.cpp
  test_state_estimate.cpp
  test_estimate_faults.cpp test_sensor_loss.cpp
  test_sensor_errors.cpp
  test_gnss_receiver.cpp
  test_latest_value_adapter.cpp
  test_reading_history.cpp
  test_tilt_filter.cpp
  test_raw_imu_adapter.cpp
  test_wheel_speed_motion.cpp
  test_imu_unit.cpp
  test_body_motion.cpp
  test_scalar_sensors.cpp
  test_local_ground.cpp
  test_mpc_controller.cpp
  test_waypoint_mission.cpp
  test_waypoint_input.cpp
  test_zone_input.cpp
  test_preview_json.cpp
  test_supervisor.cpp
  test_planner_thread.cpp
  test_route_verdict.cpp
  test_operator_mission.cpp
  test_elevation_input.cpp
  test_simulation_timing.cpp
  test_closed_loop.cpp)
target_link_libraries(controller_tests PRIVATE control::control sim::simulation mavlink_link::link app::support
  Catch2::Catch2WithMain)
catch_discover_tests(controller_tests)

# The control runtime and the guidance run on the vehicle: their tests link only the control library, with no simulation.
add_executable(guidance_tests test_control_runtime.cpp test_command_gate.cpp command_gate_reference.cpp
  test_direct_gate.cpp direct_gate_reference.cpp
  test_safety_decisions.cpp safety_decisions_reference.cpp
  test_ground_estimator.cpp test_slip_angle.cpp
  test_motion_state.cpp test_pose_smoother.cpp test_guidance_estimate.cpp
  test_guidance_runner.cpp test_guidance_lethal.cpp test_guidance_zones.cpp test_ground_costmap.cpp test_local_map.cpp
  test_tipping.cpp test_ground_recorder.cpp test_shifted_path.cpp test_shift_planner.cpp)
target_link_libraries(guidance_tests PRIVATE control::control Catch2::Catch2WithMain)
catch_discover_tests(guidance_tests)
# The QP of the MPC, against the same problem with sparse matrices, solved by OSQP.
add_executable(qp_tests test_qp_solver.cpp test_mpc_qp.cpp test_osqp_reference.cpp osqp_reference.cpp
  sparse_mpc_reference.cpp allocation_count.cpp)
target_link_libraries(qp_tests PRIVATE control::control osqpstatic Catch2::Catch2WithMain)
# allocation_count.cpp counts the calls of the C allocator.
target_link_options(qp_tests PRIVATE LINKER:--wrap=malloc,--wrap=calloc,--wrap=realloc,--wrap=aligned_alloc,--wrap=posix_memalign)
catch_discover_tests(qp_tests)
# The references round as the steps in Ada do (see assured.gpr).
set_source_files_properties(command_gate_reference.cpp direct_gate_reference.cpp safety_decisions_reference.cpp
  PROPERTIES COMPILE_OPTIONS -ffp-contract=off)
# Route planning runs on the vehicle: its tests link only the planning library, with no simulation.
add_executable(planning_tests test_map_area.cpp test_route_gate.cpp test_vehicle_planning.cpp)
target_link_libraries(planning_tests PRIVATE planning::planning Catch2::Catch2WithMain)
catch_discover_tests(planning_tests)
# The state estimator runs on the vehicle: its tests link only the estimation library, with no simulation.
add_executable(estimation_tests test_clock_mapping.cpp test_navigation_filter.cpp test_ring_buffer.cpp
  test_replaying_filter.cpp test_slope_estimator.cpp test_start_at_rest.cpp test_state_estimator.cpp)
target_link_libraries(estimation_tests PRIVATE estimation::estimation Catch2::Catch2WithMain)
catch_discover_tests(estimation_tests)
# The state estimator on drives that the simulation recorded.
add_executable(recorded_drive_tests test_recorded_drives.cpp)
target_link_libraries(recorded_drive_tests PRIVATE estimation::estimation app::support Catch2::Catch2WithMain)
catch_discover_tests(recorded_drive_tests)
# The traversability map: its tests link only the costmap library.
add_executable(costmap_tests test_costmap_grid.cpp test_costmap_estimate.cpp test_costmap_ground_map.cpp
  test_costmap_costmap.cpp
  test_costmap_footprint.cpp
  test_costmap_inflation.cpp
  test_costmap_footprint_cost.cpp
  test_costmap_rolling.cpp
  test_costmap_cover.cpp
  test_costmap_search.cpp
  test_costmap_zones.cpp
  test_costmap_learned_ground.cpp
  test_costmap_sensed_ground.cpp
  test_costmap_ground_snapshot.cpp)
target_link_libraries(costmap_tests PRIVATE costmap::costmap Catch2::Catch2WithMain)
catch_discover_tests(costmap_tests)
# Configuration documents for the controller: their tests link only the control and configuration libraries.
add_executable(config_tests test_config_fields.cpp)
target_link_libraries(config_tests PRIVATE control::control config::config Catch2::Catch2WithMain)
catch_discover_tests(config_tests)
# The bodies on MuJoCo.
add_executable(mujoco_tests test_elastic_tire.cpp test_ground_window.cpp test_mujoco_ackermann_plant.cpp
  test_mujoco_f150_plant.cpp test_mujoco_tire.cpp test_mujoco_world.cpp)
target_link_libraries(mujoco_tests PRIVATE sim::mujoco app::support Catch2::Catch2WithMain)
catch_discover_tests(mujoco_tests)
# Drives the X-Maxx on the axle model and on MuJoCo, for a table of both. It is no test.
add_executable(compare_plants compare_plants.cpp)
target_link_libraries(compare_plants PRIVATE sim::mujoco app::support)
# The recorder of the QPs that the MPC solves.
if(UGV_NAV_BUILD_QP_RECORDER)
  find_package(HDF5 REQUIRED COMPONENTS C)
  # HDF5 comes from the system, and the compiler from Spack. FindHDF5 lists the libraries that HDF5 needs too, and finds
  # those of Spack for some of them. So this links the HDF5 library alone, which gets the others from the system.
  get_filename_component(hdf5_directory ${HDF5_C_LIBRARY_hdf5} DIRECTORY)
  add_library(hdf5_system INTERFACE)
  target_include_directories(hdf5_system SYSTEM INTERFACE ${HDF5_C_INCLUDE_DIRS})
  target_link_libraries(hdf5_system INTERFACE ${HDF5_C_LIBRARY_hdf5})
  target_link_options(hdf5_system INTERFACE LINKER:-rpath-link,${hdf5_directory}:/usr/lib/${CMAKE_LIBRARY_ARCHITECTURE})
  add_library(qp_archive STATIC qp_archive.cpp)
  target_link_libraries(qp_archive PUBLIC control::control PRIVATE hdf5_system)
  add_executable(qp_archive_tests test_qp_archive.cpp)
  target_link_libraries(qp_archive_tests PRIVATE qp_archive hdf5_system Catch2::Catch2WithMain)
  catch_discover_tests(qp_archive_tests)
  # Records QPs of simulated drives in an HDF5 file. It is no test.
  add_executable(record_qps record_qps.cpp)
  target_link_libraries(record_qps PRIVATE qp_archive app::support)
endif()
# The proven parts in Ada, called from C++: their tests link only the assured library.
add_executable(assured_tests test_assured_bounded_value.cpp)
target_link_libraries(assured_tests PRIVATE assured::assured Catch2::Catch2WithMain)
catch_discover_tests(assured_tests)

add_test(NAME "build: the assured library does not use the Ada run-time library"
  COMMAND ${CMAKE_COMMAND} -D NM=${CMAKE_NM} -D LIBRARY=$<TARGET_FILE:assured::assured>
          -P ${CMAKE_CURRENT_SOURCE_DIR}/check_no_external_symbols.cmake)

find_program(GNATPROVE_EXECUTABLE gnatprove HINTS $ENV{HOME}/.alire/bin)
if(GNATPROVE_EXECUTABLE)
  # It fails on each check that GNATprove cannot prove (the switches are in assured.gpr).
  add_test(NAME "proof: the assured library"
    COMMAND ${GNATPROVE_EXECUTABLE} -j0 -P ${PROJECT_SOURCE_DIR}/src/assured/assured.gpr
            -XASSURED_BUILD_DIR=${PROJECT_BINARY_DIR}/src/assured)
  set_tests_properties("proof: the assured library" PROPERTIES LABELS proof)
else()
  message(STATUS "gnatprove is not in $ENV{HOME}/.alire/bin or on the PATH: CTest does not run the proof")
endif()

add_test(NAME "build: the configuration library has no simulation symbols"
  COMMAND ${CMAKE_COMMAND} -D NM=${CMAKE_NM} -D LIBRARY=$<TARGET_FILE:vehicle_config>
          -P ${CMAKE_CURRENT_SOURCE_DIR}/check_no_simulation_symbols.cmake)
add_test(NAME "build: the estimation library has no simulation symbols"
  COMMAND ${CMAKE_COMMAND} -D NM=${CMAKE_NM} -D LIBRARY=$<TARGET_FILE:vehicle_estimation>
          -P ${CMAKE_CURRENT_SOURCE_DIR}/check_no_simulation_symbols.cmake)
add_test(NAME "build: the control library has no simulation symbols"
  COMMAND ${CMAKE_COMMAND} -D NM=${CMAKE_NM} -D LIBRARY=$<TARGET_FILE:vehicle_control>
          -P ${CMAKE_CURRENT_SOURCE_DIR}/check_no_simulation_symbols.cmake)
add_test(NAME "build: the planning library has no simulation symbols"
  COMMAND ${CMAKE_COMMAND} -D NM=${CMAKE_NM} -D LIBRARY=$<TARGET_FILE:vehicle_planning>
          -P ${CMAKE_CURRENT_SOURCE_DIR}/check_no_simulation_symbols.cmake)
add_test(NAME "build: the check for simulation symbols finds MuJoCo"
  COMMAND ${CMAKE_COMMAND} -D NM=${CMAKE_NM} -D LIBRARY=$<TARGET_FILE:vehicle_mujoco_simulation>
          -P ${CMAKE_CURRENT_SOURCE_DIR}/check_no_simulation_symbols.cmake)
set_tests_properties("build: the check for simulation symbols finds MuJoCo" PROPERTIES
  PASS_REGULAR_EXPRESSION "uses [0-9]+ symbols of MuJoCo")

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
add_test(NAME "headless: refuses guided mode for a skid-steer" COMMAND vehicle_sim --headless --vehicle warthog
  --drive guided --duration 1)
set_tests_properties("headless: refuses guided mode for a skid-steer" PROPERTIES WILL_FAIL TRUE)
add_test(NAME "headless: refuses guided mode for a vehicle without an autopilot" COMMAND vehicle_sim --headless
  --vehicle f150 --drive guided --duration 1)
set_tests_properties("headless: refuses guided mode for a vehicle without an autopilot" PROPERTIES WILL_FAIL TRUE)
add_test(NAME "headless: drives the X-Maxx" COMMAND vehicle_sim --headless --vehicle x_maxx --duration 1)
set_tests_properties("headless: drives the X-Maxx" PROPERTIES PASS_REGULAR_EXPRESSION "vehicle: x_maxx")
add_test(NAME "headless: drives the X-Maxx behind an autopilot in guided mode"
  COMMAND vehicle_sim --headless --vehicle x_maxx --drive guided --duration 1)
set_tests_properties("headless: drives the X-Maxx behind an autopilot in guided mode" PROPERTIES
  PASS_REGULAR_EXPRESSION "vehicle: x_maxx_guided")
add_test(NAME "headless: refuses a control rate that is not positive" COMMAND vehicle_sim --headless --control-rate 0)
set_tests_properties("headless: refuses a control rate that is not positive" PROPERTIES WILL_FAIL TRUE)

add_test(NAME "headless: takes the seed of the noise"
  COMMAND vehicle_sim --set simulation.seed=3 --seed 41 --dump-config)
set_tests_properties("headless: takes the seed of the noise" PROPERTIES PASS_REGULAR_EXPRESSION "\"seed\": 41")
add_test(NAME "headless: refuses a seed that is not a whole number" COMMAND vehicle_sim --headless --seed 1.5)
set_tests_properties("headless: refuses a seed that is not a whole number" PROPERTIES
  PASS_REGULAR_EXPRESSION "simulation\\.seed: expected a whole number")

add_test(NAME "batch: prints one line of JSON for each run"
  COMMAND vehicle_sim --batch ${PROJECT_SOURCE_DIR}/examples/batch.json --jobs 2)
set_tests_properties("batch: prints one line of JSON for each run" PROPERTIES
  PASS_REGULAR_EXPRESSION "^{[^\n]*\"run\":0,[^\n]*}\n{[^\n]*\"run\":1,[^\n]*}\n$" PROCESSORS 2)
add_test(NAME "batch: refuses an option for one run"
  COMMAND vehicle_sim --batch ${PROJECT_SOURCE_DIR}/examples/batch.json --terrain ridge)
set_tests_properties("batch: refuses an option for one run" PROPERTIES
  PASS_REGULAR_EXPRESSION "--terrain does not go with --batch")

# The report gives the route cost on the planner's traversability map, and names lethal ground on it as an impasse.
add_test(NAME "headless: reports the route cost on the planner's map" COMMAND vehicle_sim --headless --duration 1)
set_tests_properties("headless: reports the route cost on the planner's map" PROPERTIES
  PASS_REGULAR_EXPRESSION "route cost: mean [0-9]+, highest [0-9]+ of 254")

# A closed course ends after its laps (--laps, default 1) and the first waypoints of the next lap; --laps 0 drives the
# whole duration.
add_test(NAME "headless: a closed course ends after one lap and the start of the next"
  COMMAND vehicle_sim --headless --scenario s_curve)
set_tests_properties("headless: a closed course ends after one lap and the start of the next" PROPERTIES
  PASS_REGULAR_EXPRESSION "laps: 1, completed")
add_test(NAME "headless: with no lap count, a closed course runs the whole duration"
  COMMAND vehicle_sim --headless --scenario s_curve --laps 0)
set_tests_properties("headless: with no lap count, a closed course runs the whole duration" PROPERTIES
  PASS_REGULAR_EXPRESSION "simulated 120\\.0 s")

# Operator missions (label "mission"): scripted gear changes, routes, approvals and waits (see tests/missions/), run
# headless on flat, dry ground for each vehicle, and the holds in Park on the incline. The turn impasse in the gate
# needs a vehicle that cannot turn tightly: the F-150.
set(operator_missions two_routes route_behind append park_resume gate breadcrumbs estop)
foreach(vehicle IN ITEMS f150 warthog x_maxx)
  foreach(mission IN LISTS operator_missions)
    add_test(NAME "mission: ${vehicle} ${mission}"
      COMMAND vehicle_sim --headless --vehicle ${vehicle} --mission ${CMAKE_CURRENT_SOURCE_DIR}/missions/${mission}.json
              --duration 150)
    set_tests_properties("mission: ${vehicle} ${mission}" PROPERTIES PASS_REGULAR_EXPRESSION "-> PASS" LABELS mission)
  endforeach()
  add_test(NAME "mission: ${vehicle} slope_hold incline"
    COMMAND vehicle_sim --headless --vehicle ${vehicle} --terrain incline
            --mission ${CMAKE_CURRENT_SOURCE_DIR}/missions/slope_hold.json --duration 150)
  set_tests_properties("mission: ${vehicle} slope_hold incline" PROPERTIES PASS_REGULAR_EXPRESSION "-> PASS" LABELS mission)
endforeach()
add_test(NAME "mission: f150 gate_turn_impasse"
  COMMAND vehicle_sim --headless --vehicle f150 --mission ${CMAKE_CURRENT_SOURCE_DIR}/missions/gate_turn_impasse.json
          --duration 150)
set_tests_properties("mission: f150 gate_turn_impasse" PROPERTIES PASS_REGULAR_EXPRESSION "-> PASS" LABELS mission)
# Lethal ground on the cliffs. "searched": the planner knows the cliff with certainty, and route search changes the
# leg beside the wall before the drive. "sensed": the planner knows the cliff at the preset confidence, the vehicle
# senses it with certainty on its local map, finds the block ahead and replans around it; with approval required, it
# holds short while the new route waits.
set(certain_cliffs --terrain cliffs --set terrains.cliffs.confidence=1 --set surfaces.dry.confidence=1)
# Only the vehicle knows this cliff.
set(sensed_cliffs --terrain cliffs --set terrains.cliffs.confidence=0 --set costmap.sensing.enabled=true
    --set costmap.sensing.confidence=1)
add_test(NAME "mission: f150 lethal_cliff searched"
  COMMAND vehicle_sim --headless --vehicle f150 ${certain_cliffs}
          --mission ${CMAKE_CURRENT_SOURCE_DIR}/missions/lethal_cliff.json --duration 120)
set_tests_properties("mission: f150 lethal_cliff searched" PROPERTIES PASS_REGULAR_EXPRESSION "-> PASS" LABELS mission)
# The route goes straight over the cliff, on the shipped confidences: search goes around it by a ramp.
foreach(vehicle f150 x_maxx warthog)
  add_test(NAME "mission: ${vehicle} over_cliff searched"
    COMMAND vehicle_sim --headless --vehicle ${vehicle} --terrain cliffs
            --mission ${CMAKE_CURRENT_SOURCE_DIR}/missions/over_cliff.json --duration 120)
  set_tests_properties("mission: ${vehicle} over_cliff searched" PROPERTIES
    PASS_REGULAR_EXPRESSION "-> PASS" LABELS mission)
endforeach()
# The yard zones: search goes around the pond across the route, and refuses a waypoint in the pond or outside the yard.
foreach(vehicle f150 x_maxx warthog)
  foreach(mission zone_detour zone_refused)
    add_test(NAME "mission: ${vehicle} ${mission}"
      COMMAND vehicle_sim --headless --vehicle ${vehicle} --set zone_set=yard
              --mission ${CMAKE_CURRENT_SOURCE_DIR}/missions/${mission}.json --duration 120)
    set_tests_properties("mission: ${vehicle} ${mission}" PROPERTIES PASS_REGULAR_EXPRESSION "-> PASS" LABELS mission)
  endforeach()
endforeach()
# The guidance stops short of a zone: on an approved route into the pond, and on a heading command.
foreach(vehicle f150 x_maxx warthog)
  add_test(NAME "mission: ${vehicle} zone_hold"
    COMMAND vehicle_sim --headless --vehicle ${vehicle} --set zone_set=yard
            --mission ${CMAKE_CURRENT_SOURCE_DIR}/missions/zone_hold.json --duration 120)
  set_tests_properties("mission: ${vehicle} zone_hold" PROPERTIES PASS_REGULAR_EXPRESSION
    "blocked: held short of a keep-out zone at .*-> PASS" FAIL_REGULAR_EXPRESSION "zone breach" LABELS mission)
  add_test(NAME "headless: ${vehicle} on a heading command stops short of a keep-out zone"
    COMMAND vehicle_sim --headless --vehicle ${vehicle} --set zone_set=yard --heading 0 --speed 5 --duration 30)
  set_tests_properties("headless: ${vehicle} on a heading command stops short of a keep-out zone" PROPERTIES
    PASS_REGULAR_EXPRESSION "blocked: held short of a keep-out zone at [0-9.]+ m ahead" FAIL_REGULAR_EXPRESSION "zone breach")
endforeach()
# The planner's map holds dry ground where the incline has ice patches. The vehicle learns the grip of the patch that
# it crosses, the grip goes onto the planner's map, and the route back is planned on it.
foreach(vehicle f150 x_maxx warthog)
  add_test(NAME "mission: ${vehicle} learned_ice"
    COMMAND vehicle_sim --headless --vehicle ${vehicle} --terrain incline --surface ice_patches --set map_surface=dry
            --mission ${CMAKE_CURRENT_SOURCE_DIR}/missions/learned_ice.json --duration 150)
  set_tests_properties("mission: ${vehicle} learned_ice" PROPERTIES PASS_REGULAR_EXPRESSION
    "ground readings on the planner's map: [0-9]+, least grip learned 0\\.(0[0-9]|1[0-2]) .*-> PASS" LABELS mission)
endforeach()
# The same without sensing: the local map holds the dry ground of the planner's map, and the ice where the vehicle drove.
foreach(vehicle f150 x_maxx warthog)
  add_test(NAME "mission: ${vehicle} learned_ice without sensing"
    COMMAND vehicle_sim --headless --vehicle ${vehicle} --terrain incline --surface ice_patches --set map_surface=dry
            --set costmap.sensing.enabled=false
            --mission ${CMAKE_CURRENT_SOURCE_DIR}/missions/learned_ice.json --duration 150)
  set_tests_properties("mission: ${vehicle} learned_ice without sensing" PROPERTIES
    PASS_REGULAR_EXPRESSION "-> PASS" LABELS mission)
endforeach()
# A stream runs along the straight route, and the planner's map holds dry ground there. The vehicle must stay on its route,
# so it drives through the stream.
foreach(vehicle f150 x_maxx warthog)
  add_test(NAME "mission: ${vehicle} stream"
    COMMAND vehicle_sim --headless --vehicle ${vehicle} --surface stream --set map_surface=dry
            --set vehicles.${vehicle}.guidance.shift.enabled=false
            --mission ${CMAKE_CURRENT_SOURCE_DIR}/missions/stream.json --duration 60)
  set_tests_properties("mission: ${vehicle} stream" PROPERTIES PASS_REGULAR_EXPRESSION
    "ground readings on the planner's map: [0-9]+, least grip learned 0\\.3[0-9] .*-> PASS" LABELS mission)
endforeach()
# As the vehicles ship, they go beside the stream, on the side where the stream does not come from.
foreach(vehicle f150 x_maxx warthog)
  add_test(NAME "mission: ${vehicle} beside the stream"
    COMMAND vehicle_sim --headless --vehicle ${vehicle} --surface stream --set map_surface=dry
            --mission ${CMAKE_CURRENT_SOURCE_DIR}/missions/stream.json --duration 60)
  set_tests_properties("mission: ${vehicle} beside the stream" PROPERTIES PASS_REGULAR_EXPRESSION
    "beside the route on cheaper ground: up to 0\\.0 m to the left, [12]\\.[0-9] m to the right.*-> PASS" LABELS mission)
endforeach()
# With six times the rolling resistance in the stream, the Warthog cannot drive through it.
add_test(NAME "mission: warthog beside a stream that would hold it"
  COMMAND vehicle_sim --headless --vehicle warthog --surface stream --set map_surface=dry
          --set "surfaces.stream.strips=[{\"points\":[[12,45],[22,10],[78,10],[88,45]],\"width\":1.2,\"edge\":0.15,\"grip\":0.35,\"drag\":6}]"
          --mission ${CMAKE_CURRENT_SOURCE_DIR}/missions/stream.json --duration 60)
set_tests_properties("mission: warthog beside a stream that would hold it" PROPERTIES
  PASS_REGULAR_EXPRESSION "-> PASS" LABELS mission)
# The way back to the path is longer than the vehicle sees ahead. It is back at each required waypoint in time.
add_test(NAME "mission: f150 back from a shift at each required waypoint"
  COMMAND vehicle_sim --headless --vehicle f150 --scenario circuit --terrain ridge --surface mud_patches
          --set map_surface=dry --sensors rtk --set costmap.sensing.enabled=true --seed 2)
set_tests_properties("mission: f150 back from a shift at each required waypoint" PROPERTIES
  PASS_REGULAR_EXPRESSION "-> PASS" LABELS mission)
# The planner's map has the wrong ground, and the vehicle senses the ground ahead. It plans its speed on that: it stays on its
# path on ice that the map does not have, and does not drive as on ice where the map has ice and the ground is dry.
add_test(NAME "mission: x_maxx slalom on ice that the map does not have"
  COMMAND vehicle_sim --headless --vehicle x_maxx --scenario slalom --surface ice --set map_surface=dry --sensors rtk
          --set costmap.sensing.enabled=true)
set_tests_properties("mission: x_maxx slalom on ice that the map does not have" PROPERTIES
  PASS_REGULAR_EXPRESSION "-> PASS" LABELS mission)
add_test(NAME "mission: f150 slalom on dry ground where the map has ice"
  COMMAND vehicle_sim --headless --vehicle f150 --scenario slalom --surface dry --set map_surface=ice --duration 85)
set_tests_properties("mission: f150 slalom on dry ground where the map has ice" PROPERTIES
  PASS_REGULAR_EXPRESSION "-> PASS" LABELS mission)
# The navigation filter fails while the vehicle drives. It finishes its route on the autopilot's filter, and takes its own
# filter back at rest.
foreach(vehicle f150 x_maxx warthog)
  add_test(NAME "mission: ${vehicle} filter_failure"
    COMMAND vehicle_sim --headless --vehicle ${vehicle} --sensors rtk
            --mission ${CMAKE_CURRENT_SOURCE_DIR}/missions/filter_failure.json --duration 150)
  set_tests_properties("mission: ${vehicle} filter_failure" PROPERTIES
    PASS_REGULAR_EXPRESSION "warning: the navigation filter failed at .*-> PASS" LABELS mission)
endforeach()
# A keep-out zone that comes across the course of a vehicle that drives, and one that comes over the vehicle, which waits
# until it is gone or takes the planner's way out.
foreach(vehicle f150 x_maxx warthog)
  foreach(mission zone_added zone_over_vehicle zone_exit)
    add_test(NAME "mission: ${vehicle} ${mission}"
      COMMAND vehicle_sim --headless --vehicle ${vehicle}
              --mission ${CMAKE_CURRENT_SOURCE_DIR}/missions/${mission}.json --duration 120)
    set_tests_properties("mission: ${vehicle} ${mission}" PROPERTIES PASS_REGULAR_EXPRESSION "-> PASS" LABELS mission)
  endforeach()
  set_tests_properties("mission: ${vehicle} zone_added" PROPERTIES FAIL_REGULAR_EXPRESSION "zone breach")
endforeach()
# On a heading command toward the cliff, the vehicle stops short of the wall that it senses with certainty.
foreach(vehicle f150 x_maxx warthog)
  add_test(NAME "headless: ${vehicle} on a heading command stops short of a cliff"
    COMMAND vehicle_sim --headless --vehicle ${vehicle} ${sensed_cliffs} --heading -30 --speed 5 --duration 30)
  set_tests_properties("headless: ${vehicle} on a heading command stops short of a cliff" PROPERTIES
    PASS_REGULAR_EXPRESSION "blocked: held short of lethal ground at [0-9.]+ m ahead" FAIL_REGULAR_EXPRESSION
    "drove over lethal ground")
endforeach()
# The preset maps state the wall with a moderate confidence, and the realistic sensors do not see the ground.
foreach(vehicle f150 x_maxx warthog)
  add_test(NAME "headless: ${vehicle} on a heading command stops short of a cliff on the preset map"
    COMMAND vehicle_sim --headless --vehicle ${vehicle} --terrain cliffs --sensors rtk --heading -30 --speed 5
            --duration 30)
  set_tests_properties("headless: ${vehicle} on a heading command stops short of a cliff on the preset map" PROPERTIES
    PASS_REGULAR_EXPRESSION "blocked: held short of lethal ground at [0-9.]+ m ahead" FAIL_REGULAR_EXPRESSION
    "drove over lethal ground")
endforeach()
# Nothing tells this vehicle of the wall, so it drives over it, and the run fails.
add_test(NAME "headless: a run that drives over a cliff on a heading command fails"
  COMMAND vehicle_sim --headless --vehicle warthog --terrain cliffs --set costmap.sensing.enabled=false
          --set terrains.cliffs.confidence=0 --heading -30 --speed 5 --duration 30)
set_tests_properties("headless: a run that drives over a cliff on a heading command fails" PROPERTIES
  PASS_REGULAR_EXPRESSION "drove over lethal ground at .*-> FAIL")
# On ice, the turn onto the heading fails at speed, and the brakes have no grip to spare.
foreach(vehicle f150 x_maxx warthog)
  add_test(NAME "headless: ${vehicle} on a heading command on ice stays in the keep-in zone"
    COMMAND vehicle_sim --headless --vehicle ${vehicle} --surface ice --set zone_set=yard --heading 230 --speed 15
            --duration 60)
  set_tests_properties("headless: ${vehicle} on a heading command on ice stays in the keep-in zone" PROPERTIES
    PASS_REGULAR_EXPRESSION "blocked: held short of the edge of the keep-in zone" FAIL_REGULAR_EXPRESSION "zone breach")
endforeach()
add_test(NAME "headless: the route verdict names a keep-out zone"
  COMMAND vehicle_sim --headless --scenario s_curve --set zone_set=yard --duration 1)
set_tests_properties("headless: the route verdict names a keep-out zone" PROPERTIES
  PASS_REGULAR_EXPRESSION "route: impassable, a keep-out zone at [0-9.]+ m")
# Marginal: the way around the cliff passes near its edge. The noise of the sensors decides whether the vehicle gets past or
# stands before lethal ground, where only reverse gets it out. The drive runs to its end without judging how it ends.
add_test(NAME "mission: f150 lethal_cliff sensed"
  COMMAND vehicle_sim --headless --vehicle f150 --sensors rtk ${sensed_cliffs}
          --mission ${CMAKE_CURRENT_SOURCE_DIR}/missions/lethal_cliff.json --duration 120)
set_tests_properties("mission: f150 lethal_cliff sensed" PROPERTIES PASS_REGULAR_EXPRESSION "-> (PASS|FAIL)" LABELS mission)
add_test(NAME "mission: the report counts the replans after a block"
  COMMAND vehicle_sim --headless --vehicle f150 --sensors rtk ${sensed_cliffs}
          --mission ${CMAKE_CURRENT_SOURCE_DIR}/missions/lethal_cliff.json --duration 120)
set_tests_properties("mission: the report counts the replans after a block" PROPERTIES
  PASS_REGULAR_EXPRESSION "replans after a block or a hold: [1-9]" LABELS mission)
add_test(NAME "mission: f150 lethal_cliff_hold sensed"
  COMMAND vehicle_sim --headless --vehicle f150 ${sensed_cliffs}
          --mission ${CMAKE_CURRENT_SOURCE_DIR}/missions/lethal_cliff_hold.json --duration 120)
set_tests_properties("mission: f150 lethal_cliff_hold sensed" PROPERTIES PASS_REGULAR_EXPRESSION "-> PASS" LABELS mission)
add_test(NAME "mission: the report names the lethal ground that blocks the course"
  COMMAND vehicle_sim --headless --vehicle f150 ${sensed_cliffs}
          --mission ${CMAKE_CURRENT_SOURCE_DIR}/missions/lethal_cliff_hold.json --duration 120)
set_tests_properties("mission: the report names the lethal ground that blocks the course" PROPERTIES
  PASS_REGULAR_EXPRESSION "blocked: held short of lethal ground at 4[01]\\.[0-9] m along the path" LABELS mission)
add_test(NAME "mission: refuses a mission file with an unknown step"
  COMMAND vehicle_sim --headless --mission ${CMAKE_CURRENT_SOURCE_DIR}/missions/bad_step.json)
set_tests_properties("mission: refuses a mission file with an unknown step" PROPERTIES WILL_FAIL TRUE LABELS mission)

# The X-Maxx, direct and guided, and the F-150 on MuJoCo (label "mujoco"): a small part of the missions and of the sweeps.
# Each drive has to complete its mission, with no exact numbers. The axle model has the full sweeps.
function(add_mujoco_test_of vehicle name passes)
  add_test(NAME "mujoco: ${name}" COMMAND vehicle_sim --headless --vehicle ${vehicle} --plant mujoco ${ARGN})
  set_tests_properties("mujoco: ${name}" PROPERTIES PASS_REGULAR_EXPRESSION "${passes}" FAIL_REGULAR_EXPRESSION
    "rolled over;zone breach;route: impassable" LABELS mujoco)
endfunction()
function(add_mujoco_test)
  add_mujoco_test_of(x_maxx ${ARGN})
endfunction()
foreach(drive IN ITEMS direct guided)
  foreach(mission IN ITEMS two_routes park_resume estop zone_detour)
    add_mujoco_test("${drive} ${mission}" "-> PASS" --drive ${drive}
      --mission ${CMAKE_CURRENT_SOURCE_DIR}/missions/${mission}.json --duration 150)
  endforeach()
  add_mujoco_test("${drive} slope_hold incline" "-> PASS" --drive ${drive} --terrain incline
    --mission ${CMAKE_CURRENT_SOURCE_DIR}/missions/slope_hold.json --duration 150)
  foreach(row IN ITEMS "circuit flat dry" "slalom flat wet" "s_curve rolling_hills dry" "figure_eight ridge dry")
    separate_arguments(fields UNIX_COMMAND "${row}")
    list(GET fields 0 scenario)
    list(GET fields 1 terrain)
    list(GET fields 2 surface)
    add_mujoco_test("${drive} ${row}" "-> PASS" --drive ${drive} --scenario ${scenario} --terrain ${terrain}
      --surface ${surface})
  endforeach()
endforeach()
add_mujoco_test("s_curve flat ice" "-> PASS" --scenario s_curve --surface ice)
add_mujoco_test("circuit flat dry rtk" "-> PASS" --scenario circuit --sensors rtk)
foreach(mission IN ITEMS two_routes park_resume estop)
  add_mujoco_test_of(f150 "f150 ${mission}" "-> PASS"
    --mission ${CMAKE_CURRENT_SOURCE_DIR}/missions/${mission}.json --duration 150)
endforeach()
add_mujoco_test_of(f150 "f150 slope_hold incline" "-> PASS" --terrain incline
  --mission ${CMAKE_CURRENT_SOURCE_DIR}/missions/slope_hold.json --duration 150)
add_mujoco_test_of(f150 "f150 circuit flat dry rtk" "-> PASS" --scenario circuit --sensors rtk)
add_mujoco_test_of(f150 "f150 circuit flat ice" "-> PASS" --scenario circuit --surface ice)
add_mujoco_test_of(f150 "f150 circuit rolling_hills dry" "-> PASS" --scenario circuit --terrain rolling_hills)
add_mujoco_test_of(f150 "f150 figure_eight ridge dry" "-> PASS" --scenario figure_eight --terrain ridge)
# A truck that is much taller than its controller knows tips over its rear wheels at the start.
add_test(NAME "mujoco: a rollover ends the run as a failure"
  COMMAND vehicle_sim --headless --vehicle x_maxx --plant mujoco --drive guided --scenario slalom --duration 20
          --set vehicles.x_maxx.actual_plant.chassis.center_of_mass.xyz=[0.24,0,0.8]
          --set vehicles.x_maxx.actual_plant.chassis.inertia.diagonal=[4,4,1])
set_tests_properties("mujoco: a rollover ends the run as a failure" PROPERTIES
  PASS_REGULAR_EXPRESSION "rolled over at [0-9.]+ s, at .*simulated [0-9]\\.[0-9] s -> FAIL" LABELS mujoco)
add_test(NAME "mujoco: a batch states the rollover"
  COMMAND vehicle_sim --batch ${CMAKE_CURRENT_SOURCE_DIR}/batch_rollover.json)
set_tests_properties("mujoco: a batch states the rollover" PROPERTIES
  PASS_REGULAR_EXPRESSION "\"result\":\"FAIL\".*\"rolled_over\":true" LABELS mujoco)
add_test(NAME "mujoco: refuses a vehicle with no sprung body"
  COMMAND vehicle_sim --headless --vehicle warthog --plant mujoco --duration 1)
set_tests_properties("mujoco: refuses a vehicle with no sprung body" PROPERTIES
  PASS_REGULAR_EXPRESSION "the plant mujoco needs a vehicle with a sprung_body section" LABELS mujoco)

# Headless sweep over the combinations of vehicle, scenario, terrain and surface in sweep_expectations.txt (label
# "sweep", run by the sweep test presets). Of the combinations with cliffs, it has only the dry circuit. A combination
# expected to pass must have its route judged traversable and complete its mission; one expected impassable must have its
# route judged so by the planner, after a short drive. One marginal is run to its end without judging how it ends. The
# guided sweep runs the X-Maxx combinations behind an ArduRover autopilot (label "guided", run by the guided test
# preset). A vehicle named x_maxx_guided runs with --vehicle x_maxx --drive guided.
# The quick test preset runs a sample of both for checks between slices; run the full sweeps before a slice ends and
# before a push.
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
    # The quick sample (label "quick"): each vehicle on every scenario (flat, dry), and on s_curve over every terrain
    # (dry) and every surface (flat).
    if((terrain STREQUAL "flat" AND surface STREQUAL "dry")
       OR (scenario STREQUAL "s_curve" AND (terrain STREQUAL "flat" OR surface STREQUAL "dry")))
      set_tests_properties("${name}" PROPERTIES LABELS "${label};quick")
    else()
      set_tests_properties("${name}" PROPERTIES LABELS ${label})
    endif()
  endforeach()
endfunction()
add_sweep_tests(sweep_expectations.txt sweep)
add_sweep_tests(guided_expectations.txt guided)

# Noisy sensors (label "sweep"): every vehicle on the circuit, flat, on dry ground, ice and mud, with the sensor noise
# of config/overlays/noisy_sensors.json. The grip estimator must tell the noise from a slide and from a slip.
foreach(vehicle IN ITEMS f150 x_maxx warthog)
  foreach(surface IN ITEMS dry ice mud)
    set(name "noisy sensors: ${vehicle} circuit flat ${surface}")
    add_test(NAME "${name}" COMMAND vehicle_sim --headless --vehicle ${vehicle} --scenario circuit --terrain flat
      --surface ${surface} --config ${PROJECT_SOURCE_DIR}/config/overlays/noisy_sensors.json)
    set_tests_properties("${name}" PROPERTIES PASS_REGULAR_EXPRESSION "-> PASS" FAIL_REGULAR_EXPRESSION
                                              "route: impassable" LABELS sweep)
  endforeach()
endforeach()

# Realistic sensors (label "sweep"): the direct rows of the quick sample on the state estimator, with the errors of
# each RTK sensor set, and on rtk with a vehicle that differs from what its controller knows
# (config/overlays/vehicle_heavier.json and vehicle_lighter.json). The rows on flat, dry ground with rtk are in the quick
# sample too. One row runs to its end without judging how it ends:
# the heavier Warthog on mud needs 3.7 m/s² to roll, and the grip margin lets the controller use 3.6 m/s².
set(marginal_sensor_rows "^warthog s_curve flat mud rtk heavier$")
file(STRINGS sweep_expectations.txt sensor_lines REGEX "^[a-z]")
foreach(line IN LISTS sensor_lines)
  separate_arguments(fields UNIX_COMMAND "${line}")
  list(GET fields 0 vehicle)
  list(GET fields 1 scenario)
  list(GET fields 2 terrain)
  list(GET fields 3 surface)
  list(GET fields 4 expectation)
  if(NOT expectation STREQUAL "pass")
    continue()
  endif()
  if(NOT ((terrain STREQUAL "flat" AND surface STREQUAL "dry")
          OR (scenario STREQUAL "s_curve" AND (terrain STREQUAL "flat" OR surface STREQUAL "dry"))))
    continue()
  endif()
  foreach(variant IN ITEMS rtk rtk_degraded "rtk heavier" "rtk lighter")
    separate_arguments(variant_fields UNIX_COMMAND "${variant}")
    list(GET variant_fields 0 sensors)
    set(arguments --headless --vehicle ${vehicle} --scenario ${scenario} --terrain ${terrain} --surface ${surface}
                  --sensors ${sensors})
    if(variant MATCHES " (.+)$")
      list(APPEND arguments --config ${PROJECT_SOURCE_DIR}/config/overlays/vehicle_${CMAKE_MATCH_1}.json)
    endif()
    set(row "${vehicle} ${scenario} ${terrain} ${surface} ${variant}")
    set(name "sensors: ${row}")
    add_test(NAME "${name}" COMMAND vehicle_sim ${arguments})
    if(row MATCHES "${marginal_sensor_rows}")
      set_tests_properties("${name}" PROPERTIES PASS_REGULAR_EXPRESSION "-> (PASS|FAIL)" LABELS sweep)
    else()
      set_tests_properties("${name}" PROPERTIES PASS_REGULAR_EXPRESSION "-> PASS" FAIL_REGULAR_EXPRESSION
                                                "route: impassable" LABELS sweep)
    endif()
    if(variant STREQUAL "rtk" AND terrain STREQUAL "flat" AND surface STREQUAL "dry")
      set_tests_properties("${name}" PROPERTIES LABELS "sweep;quick")
    endif()
  endforeach()
endforeach()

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
