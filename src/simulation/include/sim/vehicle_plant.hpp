#pragma once

#include <cmath>
#include <concepts>

#include "control/vehicle_state.hpp"

namespace sim {

using control::ControlInput;
using control::VehicleState;

// The simulated "real" vehicle: it receives commands of its drive and integrates its own dynamics, which differ from
// the model.
template<typename Plant, typename Command = ControlInput>
concept VehiclePlant =
  requires(Plant plant, const Plant& const_plant, const Command& command, const VehicleState& state, double value) {
    plant.step(command, value);
    plant.reset(state);
    plant.displace(value, value);
    { const_plant.state() } -> std::convertible_to<VehicleState>;
    // The acceleration and turn (steering angle or yaw rate) that the actuators give, in the input units of the model.
    { const_plant.actuators() } -> std::convertible_to<ControlInput>;
  };

}// namespace sim

namespace sim {

// Moves a pose sideways (positive = left) and rotates it. Tests use it to inject disturbances.
inline auto displaced(VehicleState state, double lateral_offset, double yaw_offset) -> VehicleState
{
  state.x -= lateral_offset * std::sin(state.yaw);
  state.y += lateral_offset * std::cos(state.yaw);
  state.yaw += yaw_offset;
  return state;
}

}// namespace sim
