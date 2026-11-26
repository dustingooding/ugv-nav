#include "control/ackermann_model.hpp"

#include <cmath>

namespace control {

auto AckermannModel::derivative(const VehicleState& state, const ControlInput& input) const -> StateVector
{
  return StateVector{ state.speed * std::cos(state.yaw),
    state.speed * std::sin(state.yaw),
    state.speed * std::tan(input.turn) / wheelbase,
    input.acceleration };
}

auto AckermannModel::jacobians(const VehicleState& state, const ControlInput& input) const -> ContinuousJacobians
{
  const double cos_yaw = std::cos(state.yaw);
  const double sin_yaw = std::sin(state.yaw);
  const double cos_steer = std::cos(input.turn);

  ContinuousJacobians jacobians{ .state = StateMatrix::Zero(), .input = InputMatrix::Zero() };
  jacobians.state(0, 2) = -state.speed * sin_yaw;
  jacobians.state(0, 3) = cos_yaw;
  jacobians.state(1, 2) = state.speed * cos_yaw;
  jacobians.state(1, 3) = sin_yaw;
  jacobians.state(2, 3) = std::tan(input.turn) / wheelbase;
  jacobians.input(2, 1) = state.speed / (wheelbase * cos_steer * cos_steer);
  jacobians.input(3, 0) = 1.0;
  return jacobians;
}

auto AckermannModel::feedforward_turn(double curvature, double /*speed*/) const -> double
{
  return std::atan(wheelbase * curvature);
}

}// namespace control
