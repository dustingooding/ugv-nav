#include "control/turn_response.hpp"

#include <algorithm>
#include <cmath>

namespace control {

TurnResponseEstimator::TurnResponseEstimator(const TurnResponseParams& params) : params_{ params } {}

void TurnResponseEstimator::update(double commanded_yaw_rate, double measured_yaw_rate, double elapsed)
{
  if (params_.time_constant <= 0.0 or elapsed <= 0.0) { return; }
  if (std::abs(commanded_yaw_rate) < params_.min_yaw_rate) { return; }
  const double observed = measured_yaw_rate / commanded_yaw_rate;
  if (observed < 0.0) { return; }
  // The overshoot after a yaw reversal balances the lag before it. A bound keeps a near-zero command from dominating.
  constexpr double most_observed = 2.0;
  const double gain = elapsed / (params_.time_constant + elapsed);
  estimate_ = std::clamp(estimate_ + gain * (std::min(observed, most_observed) - estimate_), params_.least_response, 1.0);
}

}// namespace control
