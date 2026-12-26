# The simulated vehicles and the closed-loop harness. Guidance and control do not link this target.
add_library(
  vehicle_simulation
  tire.cpp
  surface_contact.cpp
  wheeled_body.cpp
  ackermann_plant.cpp
  autopilot_filter.cpp
  autopilot_filter_health.cpp
  autopilot_plant.cpp
  autopilot_telemetry.cpp
  mavlink_guided_link.cpp
  skid_steer_plant.cpp
  sensor_errors.cpp
  gnss_receiver.cpp
  body_attitude.cpp
  body_motion.cpp
  imu_unit.cpp
  scalar_sensor.cpp)
add_library(sim::simulation ALIAS vehicle_simulation)
target_include_directories(vehicle_simulation PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(vehicle_simulation PUBLIC control::control estimation::estimation mavlink_link::link)
target_compile_options(vehicle_simulation PRIVATE -Wall -Wextra -Wpedantic -Wshadow -Wconversion)
