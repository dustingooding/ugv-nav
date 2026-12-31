# Rigid bodies on the MuJoCo physics engine. Only the simulation links this target.
add_library(vehicle_mujoco_simulation elastic_tire.cpp ground_window.cpp mujoco_ackermann_plant.cpp mujoco_tire.cpp mujoco_world.cpp)
add_library(sim::mujoco ALIAS vehicle_mujoco_simulation)
target_include_directories(vehicle_mujoco_simulation PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(vehicle_mujoco_simulation PUBLIC sim::simulation mujoco::mujoco)
target_compile_options(vehicle_mujoco_simulation PRIVATE -Wall -Wextra -Wpedantic -Wshadow -Wconversion)
