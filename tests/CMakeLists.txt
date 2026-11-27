include(Catch)

add_executable(
  controller_tests
  test_angles.cpp
  test_geodesy.cpp
  test_terrain.cpp
  test_terrain_gravity.cpp
  test_surface.cpp
  test_slip.cpp
  test_vehicle_body.cpp
  test_terrain_aware_model.cpp
  test_ackermann_model.cpp
  test_skid_steer_model.cpp
  test_ackermann_plant.cpp
  test_skid_steer_plant.cpp
  test_path.cpp
  test_speed_profile.cpp
  test_qp_solver.cpp
  test_reference.cpp
  test_mpc_controller.cpp
  test_waypoint_mission.cpp
  test_waypoint_input.cpp
  test_simulation_timing.cpp
  test_closed_loop.cpp)
target_link_libraries(controller_tests PRIVATE control::control app::support Catch2::Catch2WithMain)
catch_discover_tests(controller_tests)
