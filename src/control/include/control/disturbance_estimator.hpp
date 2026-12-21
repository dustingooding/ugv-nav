#pragma once

namespace control {

// A road load that the controller measured [m/s²], with its standard deviation.
struct ResistanceReading
{
  double value{};
  double tolerance{};

  auto operator==(const ResistanceReading&) const -> bool = default;
};

// Estimates the longitudinal acceleration that the prediction model does not include (mud, payload, headwind, a grade
// that no sensor shows).
// - At each control interval: the speed that the model predicted from the last measurement and the applied command,
//   minus the measured speed, per second. A low-pass filter with the given time constant smooths it.
// - Positive values are an unmodeled deceleration. The prediction uses the estimate, so speed tracking has no offset.
// - It uses only the speed measurement of the controller (wheel speed). It uses no map and no surface model.
class LongitudinalDisturbanceEstimator
{
public:
  // A time_constant <= 0 disables the estimate (it stays 0). |estimate| <= bound.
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

