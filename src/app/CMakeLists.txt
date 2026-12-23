add_library(
  app_support
  waypoint_input.cpp
  zone_input.cpp
  elevation_input.cpp
  app_settings.cpp
  knobs.cpp
  terrains.cpp
  surfaces.cpp
  sensor_sets.cpp
  sensor_switches.cpp
  scenarios.cpp
  configuration.cpp
  route_gate.cpp
  map_area.cpp
  planner_map.cpp
  route_shaping.cpp
  route_planner.cpp
  planner_thread.cpp
  teleport.cpp
  telemetry.cpp
  operator_mission.cpp)
add_library(app::support ALIAS app_support)
target_include_directories(app_support PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(app_support PUBLIC control::control config::config sim::simulation nlohmann_json::nlohmann_json)
target_compile_definitions(app_support PRIVATE CONTROLLER_CONFIG_ROOT="${PROJECT_SOURCE_DIR}/config")
target_compile_options(app_support PRIVATE -Wall -Wextra -Wpedantic -Wshadow)

add_executable(
  vehicle_sim
  main.cpp
  headless_runner.cpp
  simulation_server.cpp)
target_link_libraries(vehicle_sim PRIVATE control::control sim::simulation app::support nlohmann_json::nlohmann_json httplib::httplib)
target_compile_definitions(vehicle_sim PRIVATE CONTROLLER_WEB_ROOT="${PROJECT_SOURCE_DIR}/web")
# The documented commands run out/build/<preset>/src/vehicle_sim.
set_target_properties(vehicle_sim PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${PROJECT_BINARY_DIR}/src)
target_compile_options(vehicle_sim PRIVATE -Wall -Wextra -Wpedantic -Wshadow)
