# The traversability map: ground properties fused by confidence, and a layered costmap with nav2 cost values. It holds
# no vehicle physics: the control library builds the vehicle's cost layers on it.
add_library(
  vehicle_costmap
  grid.cpp
  estimate.cpp
  ground_map.cpp
  polygon.cpp
  footprint.cpp
  zones.cpp
  costmap.cpp
  search.cpp
  learned_ground.cpp
  sensed_ground.cpp
  ground_snapshot.cpp)
add_library(costmap::costmap ALIAS vehicle_costmap)
target_include_directories(vehicle_costmap PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_compile_options(vehicle_costmap PRIVATE -Wall -Wextra -Wpedantic -Wshadow -Wconversion)
