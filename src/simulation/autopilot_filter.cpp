#include "sim/autopilot_filter.hpp"

#include <algorithm>
#include <cmath>

namespace sim {

using control::ErrorModel;
using control::EstimateStatus;

namespace {
  // The position and attitude messages of the autopilot.
  constexpr control::StreamTiming telemetry{ .rate = 50.0, .latency = 0.02, .jitter = 0.002 };

  constexpr double wander_time{ 10.0 };// [s]
  constexpr double gnss_timeout{ 1.0 };// [s] without a fix the position is then dead reckoning
  constexpr double aiding_ends{ 7.0 };// [s] EKF3 then says that its position is not good (posRetryTimeNoVel_ms)

  auto errors_of_fix(const control::GnssSpec& gnss) -> const control::GnssFixErrors&
  {
    switch (gnss.fix) {
    case control::GnssFix::rtk_fixed:
      return gnss.rtk_fixed;
    case control::GnssFix::rtk_float:
      return gnss.rtk_float;
    case control::GnssFix::code_only:
      return gnss.code_only;
    }
    return gnss.code_only;
  }

  auto position_errors_of(const control::SensorSet& sensors) -> ErrorModel
  {
    constexpr double least{ 0.05 };// [m] of a filter on a moving vehicle
    const auto& receiver = errors_of_fix(sensors.gnss).position;
    const double fix = control::steady_deviation(receiver);
    if (fix <= least) { return { .white = 0.005, .markov_deviation = least, .markov_time = wander_time }; }
    // The filter follows the slow error of the receiver.
    return { .white = 0.005, .markov_deviation = fix, .markov_time = std::max(wander_time, receiver.markov_time) };
  }

  auto heading_errors_of(const control::SensorSet& sensors) -> ErrorModel
  {
    const double compass = control::steady_deviation(sensors.compass.heading);
    return { .white = 0.001, .markov_deviation = std::max(0.01, compass), .markov_time = wander_time };
  }

  constexpr ErrorModel speed_errors{ .white = 0.01, .markov_deviation = 0.03, .markov_time = 2.0 };// [m/s]

  auto variance_of(const ErrorModel& errors) -> double
  {
    const double deviation = control::steady_deviation(errors);
    return deviation * deviation;
  }
}// namespace

AutopilotFilter::AutopilotFilter(const control::SensorSet& sensors, std::uint32_t seed)
  : position_errors_{ position_errors_of(sensors) }, heading_errors_{ heading_errors_of(sensors) },
    speed_errors_{ speed_errors }, east_{ position_errors_, seed }, north_{ position_errors_, seed + 1 },
    heading_{ heading_errors_, seed + 2 }, speed_{ speed_errors_, seed + 3 }, stream_{ telemetry, seed + 4 }
{}

void AutopilotFilter::update(const control::VehicleState& truth, double time)
{
  if (not stream_.due(time)) { return; }
  const double elapsed = time - last_sample_.value_or(time);
  last_sample_ = time;
  auto state = truth;
  state.x = east_.read(truth.x, elapsed);
  state.y = north_.read(truth.y, elapsed);
  state.yaw = heading_.read(truth.yaw, elapsed);
  state.speed = speed_.read(truth.speed, elapsed);

  auto solution = control::exact_estimate(state, time);
  solution.position_source = control::PositionSource::external_filter;
  solution.pose_covariance.diagonal() =
    Eigen::Vector3d{ variance_of(position_errors_), variance_of(position_errors_), variance_of(heading_errors_) };
  solution.speed_variance = variance_of(speed_errors_);
  solution.status = { .position = status_at(time), .heading = EstimateStatus::aligned, .speed = status_at(time) };
  stream_.push(solution, time);
}

auto AutopilotFilter::estimate(double time) -> std::optional<control::StateEstimate>
{
  for (const auto& arrival : stream_.arrived(time)) {
    if (not latest_ or arrival.value.valid_at > latest_->valid_at) { latest_ = arrival.value; }
  }
  return latest_;
}

auto AutopilotFilter::status_at(double time) const -> EstimateStatus
{
  if (not last_fix_ or time - *last_fix_ > aiding_ends) { return EstimateStatus::invalid; }
  return time - *last_fix_ > gnss_timeout ? EstimateStatus::dead_reckoning : EstimateStatus::aligned;
}

}// namespace sim
