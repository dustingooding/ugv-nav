#pragma once

namespace control {

// Estimates the longitudinal acceleration the prediction model does not account for (mud, payload, headwind, an
// unsensed grade): each control interval, the speed the model predicted from the last measurement and the applied
// command, minus the speed measured, per second; low-pass filtered with the given time constant. Positive is an
// unmodelled deceleration. Feeding it back into the prediction makes speed tracking offset-free.
// Uses only the controller's own speed measurement (wheel speed), never a map or a surface model.
class LongitudinalDisturbanceEstimator
{
public:
  // time_constant <= 0 disables estimation (the estimate stays 0); |estimate| <= bound.
  LongitudinalDisturbanceEstimator(double time_constant, double bound);

  void update(double predicted_speed, double measured_speed, double elapsed);
  void reset() { estimate_ = 0.0; }

  [[nodiscard]] auto estimate() const -> double { return estimate_; }

private:
  double time_constant_;
  double bound_;
  double estimate_{};
};

}// namespace control

