add_library(
  vehicle_control
  control/vehicle_state.cpp
  control/geodesy.cpp
  control/terrain.cpp
  control/surface.cpp
  control/tire.cpp
  control/surface_contact.cpp
  control/wheeled_body.cpp
  control/vehicle_body.cpp
  control/drivetrain.cpp
  control/axle_grip.cpp
  control/track_grip.cpp
  control/track_speed_drive.cpp
  control/chassis.cpp
  control/imu_mount.cpp
  control/ackermann_model.cpp
  control/skid_steer_model.cpp
  control/ackermann_plant.cpp
  control/skid_steer_plant.cpp
  control/path.cpp
  control/dubins.cpp
  control/speed_profile.cpp
  control/qp_solver.cpp
  control/reference.cpp
  control/disturbance_estimator.cpp
  control/turn_response.cpp
  control/impasse_monitor.cpp
  control/grip_estimator.cpp
  control/mpc_controller.cpp
  control/waypoint_mission.cpp
  control/guidance_runner.cpp)
add_library(control::control ALIAS vehicle_control)
target_include_directories(vehicle_control PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(vehicle_control PUBLIC Eigen3::Eigen PRIVATE osqpstatic)
target_compile_options(vehicle_control PRIVATE -Wall -Wextra -Wpedantic -Wshadow -Wconversion)

add_library(
  app_support
  app/waypoint_input.cpp
  app/elevation_input.cpp
  app/app_settings.cpp
  app/knobs.cpp
  app/terrains.cpp
  app/surfaces.cpp)
add_library(app::support ALIAS app_support)
target_include_directories(app_support PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(app_support PUBLIC control::control nlohmann_json::nlohmann_json)
target_compile_options(app_support PRIVATE -Wall -Wextra -Wpedantic -Wshadow)

add_executable(
  vehicle_sim
  app/main.cpp
  app/scenarios.cpp
  app/telemetry.cpp
  app/headless_runner.cpp
  app/simulation_server.cpp)
target_link_libraries(vehicle_sim PRIVATE control::control app::support nlohmann_json::nlohmann_json httplib::httplib)
target_compile_definitions(vehicle_sim PRIVATE CONTROLLER_WEB_ROOT="${PROJECT_SOURCE_DIR}/web")
target_compile_options(vehicle_sim PRIVATE -Wall -Wextra -Wpedantic -Wshadow)
