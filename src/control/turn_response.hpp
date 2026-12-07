#pragma once

#include <vector>

#include "control/motion_model.hpp"

namespace control {

struct TurnResponseParams
{
  double time_constant{ 0.0 };// [s] low-pass time constant. A value <= 0 disables the estimate: it stays 1.
  double min_yaw_rate{ 0.05 };// [rad/s] the estimator learns only while the commanded yaw rate is at least this value
  double least_response{ 0.1 };// the estimate is at least this value

  auto operator==(const TurnResponseParams&) const -> bool = default;
};

// Estimates the fraction of the commanded yaw rate that the body turns: the turn response.
// - At each control interval: the gyro yaw rate over the yaw rate that the measured turn actuator commands. A
//   low-pass filter with the given time constant smooths it.
// - A vehicle on tracks that slip turns less than the difference of its track speeds. On mud, where holding speed takes
//   most of the grip, the body turns at a small fraction of it.
// - The estimate is between least_response and 1. A body that turns faster than the command, or against it, is in a
//   transient of the yaw rate: in a yaw reversal the body lags the tracks and then overshoots. The estimator learns
//   the overshoot (up to twice the command), so that it balances the lag. It learns nothing in an interval in which
//   the body turns against the command.
// - It uses only the gyro and the turn actuator. It uses no map and no surface model.
class TurnResponseEstimator
{
public:
  explicit TurnResponseEstimator(const TurnResponseParams& params);

  void update(double commanded_yaw_rate, double measured_yaw_rate, double elapsed);
  void reset() { estimate_ = 1.0; }

  [[nodiscard]] auto estimate() const -> double { return estimate_; }

private:
  TurnResponseParams params_;
  double estimate_{ 1.0 };
};

// A MotionModel whose body yaws at `response` times the yaw rate of the wrapped model (see TurnResponseEstimator).
// - The yaw rate and its Jacobians scale by `response`.
// - The feedforward turn is the turn input that gives the yaw rate of the path at that response.
// - It refers to the wrapped model, so it must not outlive that model.
template<MotionModel Model> struct WithTurnResponse
{
  static constexpr int yaw_row = 2;

  const Model& model;
  double response{ 1.0 };

  [[nodiscard]] auto derivative(const VehicleState& state, const ControlInput& input) const -> StateVector
  {
    StateVector rate = model.derivative(state, input);
    rate[yaw_row] *= response;
    return rate;
  }

  [[nodiscard]] auto jacobians(const VehicleState& state, const ControlInput& input) const -> ContinuousJacobians
  {
    auto jacobians = model.jacobians(state, input);
    jacobians.state.row(yaw_row) *= response;
    jacobians.input.row(yaw_row) *= response;
    return jacobians;
  }

  [[nodiscard]] auto turn_limits() const -> TurnLimits { return model.turn_limits(); }
  [[nodiscard]] auto coupled_limits() const -> std::vector<CoupledLimit> { return model.coupled_limits(); }
  [[nodiscard]] auto feedforward_turn(double curvature, double speed) const -> double
  {
    return model.feedforward_turn(curvature / response, speed);
  }
  [[nodiscard]] auto feedforward_acceleration(const VehicleState& reference, double desired) const -> double
  {
    return model.feedforward_acceleration(reference, desired);
  }
  [[nodiscard]] auto fallback_turn(double previous) const -> double { return model.fallback_turn(previous); }
};

}// namespace control
