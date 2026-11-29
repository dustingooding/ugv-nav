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
  const bool sliding = observation.saturated or shortfall(observation) > params_.shortfall_threshold;
  sliding_ = sliding;
  const double estimated = estimate();
  if (sliding and delivered < estimated) {
    // A slide the sensors confirm puts the tyres at their grip: what they delivered is it. A shortfall alone is noisier
    // evidence, filtered in.
    const double gain = observation.saturated ? 1.0 : filter_gain(elapsed, params_.drop_time_constant);
    evidence_ = estimated + gain * (delivered - estimated);
  } else {
    evidence_ += params_.recovery_rate * elapsed;
    if (not sliding) { evidence_ = std::max(evidence_, delivered); }
  }
  if (not sliding) {
    const bool probing = delivered >= params_.probe_fraction * estimated;
    caution_ = std::max(caution_ + (probing ? params_.probe_rate : params_.caution_rate) * elapsed, delivered);
  }
  evidence_ = std::min(evidence_, params_.nominal);
  caution_ = std::min(caution_, params_.nominal);
}

}// namespace control
