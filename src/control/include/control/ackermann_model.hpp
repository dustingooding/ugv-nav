#pragma once

#include <vector>

#include "control/motion_model.hpp"

namespace control {

// Kinematic bicycle about the rear axle. Turn input: front-wheel steering angle [rad].
struct AckermannModel
{
  static constexpr TurnInput turn_input{ TurnInput::steering_angle };

  double wheelbase{ 2.7 };
  double max_steering_angle{ 0.55 };
  double max_steering_rate{ 0.7 };

  [[nodiscard]] auto derivative(const VehicleState& state, const ControlInput& input) const -> StateVector;
  [[nodiscard]] auto jacobians(const VehicleState& state, const ControlInput& input) const -> ContinuousJacobians;
  [[nodiscard]] auto turn_limits() const -> TurnLimits { return { max_steering_angle, max_steering_rate }; }
  [[nodiscard]] auto coupled_limits() const -> std::vector<CoupledLimit> { return {}; }
  [[nodiscard]] auto feedforward_turn(double curvature, double speed) const -> double;
  // A planar kinematic model has no road load. The acceleration input is the net acceleration.
  [[nodiscard]] auto feedforward_acceleration(const VehicleState& /*reference*/, double desired) const -> double
  {
    return desired;
  }
  // Keep the current steering angle. A sudden straightening in a curve is less safe than holding the angle.
  [[nodiscard]] auto fallback_turn(double previous) const -> double { return previous; }
};

static_assert(MotionModel<AckermannModel>);

}// namespace control
