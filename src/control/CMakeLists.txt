add_library(
  vehicle_control
  vehicle_state.cpp
  state_estimate.cpp
  latest_value_adapter.cpp
  reading_history.cpp
  tilt_filter.cpp
  raw_imu.cpp
  wheel_speed_motion.cpp
  local_ground.cpp
  geodesy.cpp
  terrain.cpp
  surface.cpp
  vehicle_body.cpp
  drivetrain.cpp
  axle_grip.cpp
  side_grip.cpp
  guided_drive.cpp
  side_speed_drive.cpp
  chassis.cpp
  imu_mount.cpp
  ackermann_model.cpp
  skid_steer_model.cpp
  path.cpp
  dubins.cpp
  speed_profile.cpp
  qp_solver.cpp
  reference.cpp
  disturbance_estimator.cpp
  turn_response.cpp
  impasse_monitor.cpp
  grip_estimator.cpp
  ground_estimator.cpp
  mpc_controller.cpp
  waypoint_mission.cpp
  heading_walk.cpp
  zone_guard.cpp
  motion_state.cpp
  pose_smoother.cpp
  guidance_runner.cpp
  ground_costmap.cpp
  local_map.cpp
  tipping.cpp
  ground_recorder.cpp)
add_library(control::control ALIAS vehicle_control)
target_include_directories(vehicle_control PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(vehicle_control PUBLIC Eigen3::Eigen costmap::costmap PRIVATE osqpstatic)
target_compile_options(vehicle_control PRIVATE -Wall -Wextra -Wpedantic -Wshadow -Wconversion)
