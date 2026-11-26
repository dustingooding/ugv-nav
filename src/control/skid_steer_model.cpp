#include "control/skid_steer_model.hpp"

#include <cmath>

namespace control {

auto SkidSteerModel::derivative(const VehicleState& state, const ControlInput& input) const -> StateVector
{
  return StateVector{
    state.speed * std::cos(state.yaw), state.speed * std::sin(state.yaw), input.turn, input.acceleration
  };
}

auto SkidSteerModel::jacobians(const VehicleState& state, const ControlInput& /*input*/) const -> ContinuousJacobians
{
  ContinuousJacobians jacobians{ .state = StateMatrix::Zero(), .input = InputMatrix::Zero() };
  jacobians.state(0, 2) = -state.speed * std::sin(state.yaw);
  jacobians.state(0, 3) = std::cos(state.yaw);
  jacobians.state(1, 2) = state.speed * std::cos(state.yaw);
  jacobians.state(1, 3) = std::sin(state.yaw);
  jacobians.input(2, 1) = 1.0;
  jacobians.input(3, 0) = 1.0;
  return jacobians;
}

auto SkidSteerModel::coupled_limits() const -> std::vector<CoupledLimit>
{
  const double half_track = track_width / 2.0;
  return { { .speed_coefficient = 1.0, .turn_coefficient = half_track, .lower = -max_track_speed, .upper = max_track_speed },
    { .speed_coefficient = 1.0, .turn_coefficient = -half_track, .lower = -max_track_speed, .upper = max_track_speed } };
}

}// namespace control
