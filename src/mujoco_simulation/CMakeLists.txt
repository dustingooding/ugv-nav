# Rigid bodies on the MuJoCo physics engine. Only the simulation links this target.
add_library(vehicle_mujoco_simulation mujoco_world.cpp)
add_library(sim::mujoco ALIAS vehicle_mujoco_simulation)
target_include_directories(vehicle_mujoco_simulation PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(vehicle_mujoco_simulation PUBLIC mujoco::mujoco)
target_compile_options(vehicle_mujoco_simulation PRIVATE -Wall -Wextra -Wpedantic -Wshadow -Wconversion)
