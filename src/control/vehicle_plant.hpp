#pragma once

#include <cmath>
#include <concepts>

#include "control/vehicle_state.hpp"

namespace control {

// The simulated "real" vehicle: receives commands, integrates its own (imperfect) dynamics.
template<typename Plant>
concept VehiclePlant =
  requires(Plant plant, const Plant& const_plant, const ControlInput& command, const VehicleState& state, double value) {
    plant.step(command, value);
    plant.reset(state);
    plant.displace(value, value);
    { const_plant.state() } -> std::convertible_to<VehicleState>;
    // Achieved acceleration and turn (steering angle or yaw rate), in the model's input units.
    { const_plant.actuators() } -> std::convertible_to<ControlInput>;
  };

}// namespace control

namespace control {

// Shifts a pose sideways (positive = left) and rotates it; used to inject disturbances.
inline auto displaced(VehicleState state, double lateral_offset, double yaw_offset) -> VehicleState
{
  state.x -= lateral_offset * std::sin(state.yaw);
  state.y += lateral_offset * std::cos(state.yaw);
  state.yaw += yaw_offset;
  return state;
}

}// namespace control
