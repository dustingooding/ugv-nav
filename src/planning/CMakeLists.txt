# Route planning: the planner with its traversability map, the approval gate, and the route supervisor on the control
# side. It runs on the vehicle, so it links the control library and not the simulation.
add_library(
  vehicle_planning
  map_area.cpp
  planner_map.cpp
  route_shaping.cpp
  route_gate.cpp
  route_planner.cpp
  planner_thread.cpp)
add_library(planning::planning ALIAS vehicle_planning)
target_include_directories(vehicle_planning PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(vehicle_planning PUBLIC control::control)
target_compile_options(vehicle_planning PRIVATE -Wall -Wextra -Wpedantic -Wshadow -Wconversion)
