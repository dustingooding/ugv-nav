#pragma once

#include <vector>

#include "control/motion_model.hpp"

namespace control {

// A MotionModel with an extra constant longitudinal deceleration (an estimated unmodelled load, see
// LongitudinalDisturbanceEstimator): it is subtracted from the predicted speed rate and fed forward in the
// acceleration input, so the MPC plans with the load it has observed. The Jacobians are unchanged (the load is
// constant), so the QP structure is too. Refers to the wrapped model; it does not outlive it.
template<MotionModel Model> struct WithLongitudinalDisturbance
{
  const Model& model;
  double deceleration{};

  [[nodiscard]] auto derivative(const VehicleState& state, const ControlInput& input) const -> StateVector
  {
    StateVector rate = model.derivative(state, input);
    rate[3] -= deceleration;
    return rate;
  }

  [[nodiscard]] auto jacobians(const VehicleState& state, const ControlInput& input) const -> ContinuousJacobians
  {
    return model.jacobians(state, input);
  }

  [[nodiscard]] auto turn_limits() const -> TurnLimits { return model.turn_limits(); }
  [[nodiscard]] auto coupled_limits() const -> std::vector<CoupledLimit> { return model.coupled_limits(); }
  [[nodiscard]] auto feedforward_turn(double curvature, double speed) const -> double
  {
    return model.feedforward_turn(curvature, speed);
  }
  [[nodiscard]] auto feedforward_acceleration(const VehicleState& reference, double desired) const -> double
  {
    return model.feedforward_acceleration(reference, desired) + deceleration;
  }
  [[nodiscard]] auto fallback_turn(double previous) const -> double { return model.fallback_turn(previous); }
};

}// namespace control

