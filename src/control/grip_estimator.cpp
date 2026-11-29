#include "control/grip_estimator.hpp"

#include <algorithm>
#include <cmath>

namespace control {

namespace {
  auto magnitude(const PlanarAcceleration& acceleration) -> double
  {
    return std::hypot(acceleration.longitudinal, acceleration.lateral);
  }

  // How far the ground fell short of what was asked, in whichever direction it fell shortest.
  auto shortfall(const GripObservation& observation) -> double
  {
    const auto& asked = observation.demanded;
    const auto& got = observation.delivered;
    return std::max(std::abs(asked.longitudinal) - std::abs(got.longitudinal), std::abs(asked.lateral) - std::abs(got.lateral));
  }

  auto filter_gain(double elapsed, double time_constant) -> double { return elapsed / (time_constant + elapsed); }
}// namespace

void GripEstimator::update(const GripObservation& observation, double elapsed)
{
  if (elapsed <= 0.0 or not std::isfinite(params_.nominal)) { return; }
  const double delivered = magnitude(observation.delivered);
  const bool sliding = shortfall(observation) > params_.shortfall_threshold;
  if (sliding and delivered < estimate_) {
    estimate_ += filter_gain(elapsed, params_.drop_time_constant) * (delivered - estimate_);
  } else {
    estimate_ += params_.recovery_rate * elapsed;
    if (not sliding) { estimate_ = std::max(estimate_, delivered); }
  }
  estimate_ = std::min(estimate_, params_.nominal);
}

}// namespace control
