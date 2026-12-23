#include "estimation/state_estimator.hpp"

#include <algorithm>
#include <cmath>

namespace estimation {

namespace {
  constexpr std::size_t most_recent_readings{ 512 };

  auto correlated_error(const control::ErrorModel& error) -> CorrelatedError
  {
    CorrelatedError correlated{ .deviation = std::hypot(error.markov_deviation, error.bias) };
    if (error.markov_time > 0.0) { correlated.time = error.markov_time; }
    return correlated;
  }

  auto due(const std::optional<double>& last, double now, double period) -> bool
  {
    constexpr double tolerance{ 1e-6 };
    return not last or now - *last >= period - tolerance;
  }
}// namespace

auto state_estimator_params(const control::SensorSet& sensors,
  const Eigen::Isometry3d& imu_mount,
  const Eigen::Isometry3d& antenna) -> StateEstimatorParams
{
  const auto& gnss = sensors.gnss;
  return { .filter = { .imu_mount = imu_mount,
             .antenna = antenna.translation(),
             .acceleration = sensors.imu.acceleration,
             .angular_rate = sensors.imu.angular_rate,
             .rtk_fixed = correlated_error(gnss.rtk_fixed.position),
             .rtk_float = correlated_error(gnss.rtk_float.position),
             .code_only = correlated_error(gnss.code_only.position),
             .compass = sensors.compass.heading },
    .replay = {},
    .imu_clock = { .least_latency = sensors.imu.timing.latency },
    .gnss_clock = { .least_latency = gnss.timing.latency },
    .standstill = { .wheel_deviation = control::steady_deviation(sensors.wheel_speed.speed) },
    .rolling = {},
    .compass = { .white = sensors.compass.heading.white, .drive_coupling = sensors.compass.drive_coupling } };
}

StateEstimator::StateEstimator(const StateEstimatorParams& params)
  : params_{ params }, imu_clock_{ params.imu_clock }, gnss_clock_{ params.gnss_clock },
    recent_{ most_recent_readings, {} }
{}

void StateEstimator::reset() { *this = StateEstimator{ params_ }; }

void StateEstimator::receive(const control::RawImuReading& reading, double arrival)
{
  imu_clock_.observe(reading.stamp, arrival);
  auto dated = reading;
  dated.stamp = *imu_clock_.local_time(reading.stamp);
  if (filter_) { filter_->add(dated); }

  if (not recent_.empty() and dated.stamp <= recent_[recent_.size() - 1].stamp) { return; }
  if (recent_.full()) { recent_.pop_front(); }
  recent_.insert(recent_.size(), dated);
  while (recent_[1 < recent_.size() ? 1 : 0].stamp < dated.stamp - params_.standstill.window) { recent_.pop_front(); }
  stands_still_ = shows_standstill();
  if (filter_) {
    tell_motion();
  } else {
    try_start();
  }
}

void StateEstimator::receive(const control::GnssReading& fix, double arrival)
{
  gnss_clock_.observe(fix.stamp, arrival);
  auto dated = fix;
  dated.stamp = *gnss_clock_.local_time(fix.stamp);
  if (not fix_ or dated.stamp > fix_->stamp) { fix_ = dated; }
  if (filter_) { filter_->add(ReplayingFilter::Correction{ dated }); }
}

void StateEstimator::receive_compass(const control::Reading& heading, double drive_fraction)
{
  if (compass_ and heading.measured_at <= compass_->stamp) { return; }
  compass_ = CompassReading{ .yaw = heading.value,
    .deviation = std::hypot(params_.compass.white, params_.compass.drive_coupling * drive_fraction),
    .stamp = heading.measured_at };
  if (filter_ and due(last_compass_used_, compass_->stamp, params_.compass.period)) {
    filter_->add(*compass_);
    last_compass_used_ = compass_->stamp;
  }
}

auto StateEstimator::shows_standstill() const -> bool
{
  const auto& limits = params_.standstill;
  const auto count = recent_.size();
  const auto wheels_turn = wheel_speed_ and std::abs(wheel_speed_->value) > 3.0 * limits.wheel_deviation;
  const auto fix_moves = fix_
                         and std::hypot(fix_->velocity_east, fix_->velocity_north)
                               > limits.fix_deviations * fix_->velocity_deviation;
  if (count < 2 or recent_[count - 1].stamp - recent_[0].stamp < limits.window or wheels_turn or fix_moves) {
    return false;
  }
  Eigen::Array3d force_sum = Eigen::Array3d::Zero();
  Eigen::Array3d rate_sum = Eigen::Array3d::Zero();
  for (std::size_t index = 0; index < count; ++index) {
    force_sum += recent_[index].specific_force.array();
    rate_sum += recent_[index].angular_rate.array();
  }
  const Eigen::Array3d mean_force = force_sum / static_cast<double>(count);
  const Eigen::Array3d mean_rate = rate_sum / static_cast<double>(count);
  Eigen::Array3d force_squares = Eigen::Array3d::Zero();
  Eigen::Array3d rate_squares = Eigen::Array3d::Zero();
  for (std::size_t index = 0; index < count; ++index) {
    force_squares += (recent_[index].specific_force.array() - mean_force).square();
    rate_squares += (recent_[index].angular_rate.array() - mean_rate).square();
  }
  const auto within = [&](const Eigen::Array3d& squares, double noise) {
    constexpr double least_noise{ 1e-6 };// of a unit with no noise
    const double most = limits.noise_ratio * std::max(noise, least_noise);
    return squares.maxCoeff() / static_cast<double>(count) <= most * most;
  };
  return within(force_squares, params_.filter.acceleration.white)
         and within(rate_squares, params_.filter.angular_rate.white);
}

// The start needs `start_rest` of standstill, a fix and a compass reading.
void StateEstimator::try_start()
{
  const auto& newest = recent_[recent_.size() - 1];
  if (not stands_still_) {
    rest_since_.reset();
    rest_force_sum_.setZero();
    rest_readings_ = 0;
    return;
  }
  if (not rest_since_) { rest_since_ = newest.stamp; }
  rest_force_sum_ += newest.specific_force;
  ++rest_readings_;
  if (newest.stamp - *rest_since_ < params_.start_rest or not fix_ or not compass_) { return; }

  auto start = start_at_rest(params_.filter, rest_force_sum_ / rest_readings_, *fix_, *compass_);
  // The vehicle stands still, so the fix and the heading are true now too.
  start.time = newest.stamp;
  filter_.emplace(params_.filter, start, params_.replay);
  filter_->add(newest);
  auto fix = *fix_;
  auto compass = *compass_;
  fix.stamp = newest.stamp;
  compass.stamp = newest.stamp;
  filter_->add(ReplayingFilter::Correction{ fix });
  filter_->add(compass);
  last_compass_used_ = compass.stamp;
}

void StateEstimator::tell_motion()
{
  const auto& newest = recent_[recent_.size() - 1];
  if (stands_still_) {
    if (not due(last_motion_reading_, newest.stamp, params_.standstill.period)) { return; }
    filter_->add(Standstill{ .velocity_deviation = params_.standstill.velocity_deviation,
      .turn_rate_deviation = params_.standstill.turn_rate_deviation,
      .stamp = newest.stamp });
  } else {
    if (sliding_ or not due(last_motion_reading_, newest.stamp, params_.rolling.period)) { return; }
    const double lateral_force = (params_.filter.imu_mount.linear() * newest.specific_force).y();
    filter_->add(RollingStraight{
      .lateral_deviation =
        std::hypot(params_.rolling.least_deviation, params_.rolling.slip_per_force * lateral_force),
      .stamp = newest.stamp });
  }
  last_motion_reading_ = newest.stamp;
}

auto StateEstimator::estimate() const -> std::optional<control::StateEstimate>
{
  if (not filter_) { return std::nullopt; }
  return filter_->filter().estimate();
}

}// namespace estimation
