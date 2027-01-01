#pragma once

#include <vector>

#include "control/motion_model.hpp"

namespace control {

// Differential-drive (unicycle) kinematics about the geometric center. Turn input: yaw rate [rad/s]. Left and right
// side speeds are v ∓ yaw_rate · track_width / 2. Each is limited to max_side_speed.
struct SkidSteerModel
{
  static constexpr TurnInput turn_input{ TurnInput::yaw_rate };

  double track_width{ 1.2 };
  double max_side_speed{ 5.0 };
  double max_yaw_rate{ 1.5 };
  double max_yaw_acceleration{ 3.0 };

  [[nodiscard]] auto derivative(const VehicleState& state, const ControlInput& input) const -> StateVector;
  [[nodiscard]] auto jacobians(const VehicleState& state, const ControlInput& input) const -> ContinuousJacobians;
  [[nodiscard]] auto turn_limits() const -> TurnLimits { return { max_yaw_rate, max_yaw_acceleration }; }
  [[nodiscard]] auto coupled_limits() const -> std::vector<CoupledLimit>;
  [[nodiscard]] auto feedforward_turn(double curvature, double speed) const -> double { return speed * curvature; }
  // A planar kinematic model has no road load. The acceleration input is the net acceleration.
  [[nodiscard]] auto feedforward_acceleration(const VehicleState& /*reference*/, double desired) const -> double
  {
    return desired;
  }
  // Stop the turn. A yaw rate held while braking to rest pivots the vehicle in place.
  [[nodiscard]] auto fallback_turn(double /*previous*/) const -> double { return 0.0; }
};

static_assert(MotionModel<SkidSteerModel>);

}// namespace control
