#include "mavlink_link/autopilot_estimate.hpp"

#include <algorithm>
#include <cmath>

namespace mavlink_link {

using control::EstimateStatus;
using control::StateEstimate;

namespace {
  // How many deviations an innovation spans at `ratio` of its gate, and at least one.
  auto widening(double ratio, double gate) -> double { return std::max(1.0, ratio * gate); }

  // [m] What a receiver that states no accuracy can do with this kind of fix.
  auto declared_position_deviation(int fix) -> double
  {
    switch (fix) {
    case GPS_FIX_TYPE_RTK_FIXED:
      return 0.05;
    case GPS_FIX_TYPE_RTK_FLOAT:
      return 0.5;
    default:
      return 3.0;
    }
  }
  constexpr double declared_speed_deviation{ 0.3 };// [m/s]

  constexpr double reject_ratio{ 1.0 };

  auto quality(bool good, bool aided) -> EstimateStatus
  {
    if (not good) { return EstimateStatus::invalid; }
    return aided ? EstimateStatus::aligned : EstimateStatus::dead_reckoning;
  }
}// namespace

auto AutopilotEstimateAdapter::update(const CompanionMeasurement& measurement, const AutopilotClock& clock)
  -> std::optional<StateEstimate>
{
  const auto valid_at = clock.local_time(measurement.measured_at);
  if (not measurement.state or not valid_at) { return std::nullopt; }

  const auto& state = *measurement.state;
  watch_steps({ .time = measurement.measured_at, .position = { state.x, state.y }, .velocity = measurement.velocity });
  StateEstimate estimate{ .valid_at = *valid_at,
    .state = state,
    .position_source = control::PositionSource::external_filter,
    .position_resets = position_resets_,
    .odom_to_map = { .translation = position_steps_ } };
  const bool reported =
    measurement.filter and measurement.measured_at - measurement.filter->time <= settings_.status_timeout;
  if (not reported) { return estimate; }

  const auto& filter = measurement.filter->sample;
  const double heading_deviation =
    settings_.heading_deviation * widening(filter.compass_ratio, settings_.heading_gate);
  estimate.status.heading = filter.attitude_good ? EstimateStatus::aligned : EstimateStatus::invalid;
  estimate.pose_covariance(2, 2) = heading_deviation * heading_deviation;
  watch_aiding(measurement, filter);
  if (not aiding_) { return estimate; }

  const auto unaided = unaided_time(measurement.measured_at);
  const bool moves = filter.velocity_good and not filter.constant_position;
  estimate.status.position = quality(filter.position_good and not filter.constant_position, not unaided);
  estimate.status.speed = quality(moves, not unaided);

  const double drift_time = unaided.value_or(0.0);
  const double speed_drift = settings_.drift_acceleration * drift_time;
  const double position_drift = (aiding_->speed_deviation + speed_drift / 2.0) * drift_time;
  const double position_deviation = std::hypot(aiding_->position_deviation, position_drift);
  // The vehicle moves on during the doubt about the clock.
  const Eigen::Vector2d along = measurement.velocity * clock.uncertainty(*valid_at);
  estimate.pose_covariance.topLeftCorner<2, 2>() =
    position_deviation * position_deviation * Eigen::Matrix2d::Identity() + along * along.transpose();
  estimate.speed_variance = aiding_->speed_deviation * aiding_->speed_deviation + speed_drift * speed_drift;
  return estimate;
}

void AutopilotEstimateAdapter::watch_aiding(const CompanionMeasurement& measurement, const FilterStatusSample& filter)
{
  if (not measurement.gnss) { return; }
  const auto& [fix_at, receiver] = *measurement.gnss;
  const bool has_fix = receiver.fix >= GPS_FIX_TYPE_3D_FIX
                       and measurement.measured_at - fix_at <= settings_.gnss_timeout;
  const bool uses_fix = filter.position_good and not filter.gnss_glitching and filter.position_ratio < reject_ratio;
  if (not has_fix or not uses_fix) { return; }
  aiding_ = Aiding{ .fix_at = fix_at,
    .position_deviation = receiver.position_deviation.value_or(declared_position_deviation(receiver.fix))
                          * widening(filter.position_ratio, settings_.position_gate),
    .speed_deviation = receiver.speed_deviation.value_or(declared_speed_deviation)
                       * widening(filter.velocity_ratio, settings_.velocity_gate) };
}

void AutopilotEstimateAdapter::watch_steps(const Solution& solution)
{
  if (last_solution_) {
    const double elapsed = solution.time - last_solution_->time;
    if (elapsed == 0.0) { return; }
    const Eigen::Vector2d driven = (solution.velocity + last_solution_->velocity) / 2.0 * elapsed;
    const Eigen::Vector2d step = solution.position - last_solution_->position - driven;
    constexpr double noise_deviations{ 5.0 };
    const double noise = aiding_ ? noise_deviations * aiding_->position_deviation : 0.0;
    if (step.norm() > std::max(settings_.least_step, noise)) {
      position_steps_ += step;
      ++position_resets_;
    }
  }
  last_solution_ = solution;
}

auto AutopilotEstimateAdapter::unaided_time(double time) const -> std::optional<double>
{
  const double age = time - aiding_->fix_at;
  return age > settings_.gnss_timeout ? std::optional{ age } : std::nullopt;
}

void AutopilotEstimateAdapter::reset()
{
  aiding_.reset();
  last_solution_.reset();
  position_steps_.setZero();
  position_resets_ = 0;
}

}// namespace mavlink_link
