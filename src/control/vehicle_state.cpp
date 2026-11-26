#include "control/vehicle_state.hpp"

namespace control {

auto to_vector(const VehicleState& state) -> StateVector
{
  return StateVector{ state.x, state.y, state.yaw, state.speed };
}

auto to_vector(const ControlInput& input) -> InputVector { return InputVector{ input.acceleration, input.turn }; }

auto to_state(const StateVector& vector) -> VehicleState
{
  return VehicleState{ .x = vector[0], .y = vector[1], .yaw = vector[2], .speed = vector[3] };
}

auto to_input(const InputVector& vector) -> ControlInput
{
  return ControlInput{ .acceleration = vector[0], .turn = vector[1] };
}

}// namespace control
