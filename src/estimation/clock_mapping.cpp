#include "estimation/clock_mapping.hpp"

#include <algorithm>

namespace estimation {

void ClockMapping::observe(double stamp, double arrival)
{
  const double difference = arrival - stamp;
  if (not least_difference_) {
    start(difference, arrival);
    return;
  }
  const double elapsed = std::max(0.0, arrival - last_arrival_);
  last_arrival_ = std::max(last_arrival_, arrival);
  *least_difference_ = std::min(*least_difference_ + params_.max_rate_error * elapsed, difference);
  if (difference - *least_difference_ < params_.step) {
    late_samples_ = 0;
    return;
  }
  least_late_difference_ = late_samples_ == 0 ? difference : std::min(least_late_difference_, difference);
  ++late_samples_;
  if (late_samples_ >= params_.step_samples) { start(least_late_difference_, arrival); }
}

auto ClockMapping::local_time(double stamp) const -> std::optional<double>
{
  return least_difference_.transform(
    [&](double least_difference) { return stamp + least_difference - params_.least_latency; });
}

void ClockMapping::reset()
{
  least_difference_.reset();
  late_samples_ = 0;
}

void ClockMapping::start(double difference, double arrival)
{
  least_difference_ = difference;
  last_arrival_ = arrival;
  late_samples_ = 0;
}

}// namespace estimation
