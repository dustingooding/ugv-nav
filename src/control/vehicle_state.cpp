#include "control/vehicle_state.hpp"

#include <algorithm>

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

auto is_finite(const VehicleState& state) -> bool { return to_vector(state).allFinite(); }

auto is_finite(const ControlInput& input) -> bool { return to_vector(input).allFinite(); }

auto within_limits(VehicleState state, const LongitudinalLimits& limits) -> VehicleState
{
  state.speed = std::clamp(state.speed, 0.0, std::max(limits.max_speed, limits.max_reverse_speed));
  return state;
}

auto within_limits(ControlInput input, const LongitudinalLimits& limits, const TurnLimits& turn) -> ControlInput
{
  input.acceleration = std::clamp(input.acceleration, -limits.max_deceleration, limits.max_acceleration);
  input.turn = std::clamp(input.turn, -turn.max_turn, turn.max_turn);
  return input;
}

}// namespace control
