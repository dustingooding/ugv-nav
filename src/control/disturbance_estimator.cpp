#include "control/disturbance_estimator.hpp"

#include <algorithm>

namespace control {

namespace {
  // Below this speed the vehicle is at rest: its brakes or stiction hold it. Then the difference between predicted and
  // measured speed shows nothing about the rolling load.
  constexpr double rest_speed = 1e-3;
}// namespace

LongitudinalDisturbanceEstimator::LongitudinalDisturbanceEstimator(double time_constant, double bound)
  : time_constant_{ time_constant }, bound_{ bound }
{}

void LongitudinalDisturbanceEstimator::update(double predicted_speed, double measured_speed, double elapsed)
{
  if (time_constant_ <= 0.0 or elapsed <= 0.0) { return; }
  if (predicted_speed <= rest_speed and measured_speed <= rest_speed) { return; }
  const double observed = (predicted_speed - measured_speed) / elapsed;
  const double gain = elapsed / (time_constant_ + elapsed);
  estimate_ = std::clamp(estimate_ + gain * (observed - estimate_), -bound_, bound_);
}

}// namespace control

