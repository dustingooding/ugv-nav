#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include "control/motion_model.hpp"
#include "control/terrain.hpp"
#include "control/vehicle_body.hpp"

namespace control {

// How the grade along a heading changes as the vehicle moves from the point of measurement: the IMU pitch rate divided
// by the speed. This is the local curve of the ground. It is not the map ahead.
struct GradeTrend
{
  double x{};
  double y{};
  double yaw{};
  double change_per_meter{};// change of rise over run per meter along `yaw` from (x, y)
  // [m] Distance along `yaw` after which the grade stays constant.
  double extent{ std::numeric_limits<double>::infinity() };
};

// Wraps a planar kinematic model with the effects of driving over terrain:
// - The acceleration input is the drive acceleration. The model subtracts the road load (grade, rolling resistance,
//   drag).
// - Speed is along the surface, so the map-frame velocity is scaled by cos θ, for pitch θ along the heading.
// It satisfies MotionModel, so MpcController<TerrainAwareModel<...>> predicts grade loads with no change to the QP.
template<MotionModel Kinematics> struct TerrainAwareModel
{
  static constexpr TurnInput turn_input{ Kinematics::turn_input };

  Kinematics kinematics{};
  Terrain terrain{};
  VehicleBody body{};
  GradeTrend grade_trend{};

  [[nodiscard]] auto derivative(const VehicleState& state, const ControlInput& input) const -> StateVector
  {
    StateVector rate = kinematics.derivative(state, input);
    const double horizontal = horizontal_fraction(state);
    rate[0] *= horizontal;
    rate[1] *= horizontal;
    rate[3] -= load(state);
    return rate;
  }

  // Kinematic Jacobians are analytic. The dependence of the terrain factors on the state uses central differences.
  [[nodiscard]] auto jacobians(const VehicleState& state, const ControlInput& input) const -> ContinuousJacobians
  {
    auto jacobians = kinematics.jacobians(state, input);
    const StateVector planar_rate = kinematics.derivative(state, input);
    const double horizontal = horizontal_fraction(state);
    const auto horizontal_gradient = state_gradient([this](const VehicleState& s) { return horizontal_fraction(s); }, state);
    const auto load_gradient = state_gradient([this](const VehicleState& s) { return load(s); }, state);

    for (int row = 0; row < 2; ++row) {
      jacobians.state.row(row) = horizontal * jacobians.state.row(row) + planar_rate[row] * horizontal_gradient.transpose();
      jacobians.input.row(row) *= horizontal;
    }
    jacobians.state.row(3) -= load_gradient.transpose();
    return jacobians;
  }

  [[nodiscard]] auto turn_limits() const -> TurnLimits { return kinematics.turn_limits(); }
  [[nodiscard]] auto coupled_limits() const -> std::vector<CoupledLimit> { return kinematics.coupled_limits(); }
  [[nodiscard]] auto feedforward_turn(double curvature, double speed) const -> double
  {
    return kinematics.feedforward_turn(curvature, speed);
  }
  [[nodiscard]] auto fallback_turn(double previous) const -> double { return kinematics.fallback_turn(previous); }
  // The drive for a `desired` net acceleration: the road load is fed forward.
  [[nodiscard]] auto feedforward_acceleration(const VehicleState& reference, double desired) const -> double
  {
    return kinematics.feedforward_acceleration(reference, desired) + load(reference);
  }

  [[nodiscard]] auto slope(const VehicleState& state) const -> double
  {
    const double along = (state.x - grade_trend.x) * std::cos(grade_trend.yaw)
                         + (state.y - grade_trend.y) * std::sin(grade_trend.yaw);
    const double traveled = std::clamp(along, -grade_trend.extent, grade_trend.extent);
    return terrain.slope_along(state.x, state.y, state.yaw) + grade_trend.change_per_meter * traveled;
  }

private:
  [[nodiscard]] auto horizontal_fraction(const VehicleState& state) const -> double
  {
    const double rise = slope(state);
    return 1.0 / std::sqrt(1.0 + rise * rise);
  }

  [[nodiscard]] auto load(const VehicleState& state) const -> double { return road_load(body, state.speed, slope(state)); }

  template<typename Function> static auto state_gradient(Function function, const VehicleState& state) -> StateVector
  {
    constexpr double step = 1e-6;
    StateVector gradient;
    for (int index = 0; index < state_size; ++index) {
      StateVector plus = to_vector(state);
      StateVector minus = plus;
      plus[index] += step;
      minus[index] -= step;
      gradient[index] = (function(to_state(plus)) - function(to_state(minus))) / (2.0 * step);
    }
    return gradient;
  }
};

}// namespace control
