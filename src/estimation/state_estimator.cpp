#include "estimation/state_estimator.hpp"

#include <algorithm>
#include <cmath>

#include "control/vehicle_body.hpp"

namespace estimation {

namespace {
  constexpr std::size_t most_recent_readings{ 512 };
  constexpr std::size_t most_recent_fixes{ 32 };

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

  // The lever-arm filter gives the acceleration, so its time constant is the delay.
  auto slope_params(const StateEstimatorParams& params) -> SlopeParams
  {
    auto slope = params.slope;
    slope.motion_delay = params.turn_time_constant;
    return slope;
  }
}// namespace

auto state_estimator_params(const control::SensorSet& sensors,
  const Eigen::Isometry3d& imu_mount,
  const Eigen::Isometry3d& antenna,
  const control::SuspensionResponse& suspension,
  const control::GrippingSlip& slip) -> StateEstimatorParams
{
  const auto& gnss = sensors.gnss;
  return { .filter = { .imu_mount = imu_mount,
             .antenna = antenna.translation(),
             .acceleration = sensors.imu.acceleration,
             .angular_rate = sensors.imu.angular_rate,
             .rtk_fixed = correlated_error(gnss.rtk_fixed.position),
             .rtk_float = correlated_error(gnss.rtk_float.position),
             .code_only = correlated_error(gnss.code_only.position),
             .compass = sensors.compass.heading,
             .wheel_scale_deviation = sensors.wheel_speed.speed.scale,
             .wheel_slip_deviation = slip.wheel },
    .replay = {},
    .imu_clock = { .least_latency = sensors.imu.timing.latency },
    .gnss_clock = { .least_latency = gnss.timing.latency },
    .standstill = { .wheel_deviation = control::steady_deviation(sensors.wheel_speed.speed) },
    .rolling = { .slip_per_force = slip.side },
    .compass = { .white = sensors.compass.heading.white, .drive_coupling = sensors.compass.drive_coupling },
    .wheels = { .noise = control::steady_deviation(sensors.wheel_speed.speed) },
    .slope = { .suspension = suspension, .angular_rate_noise = sensors.imu.angular_rate.white } };
}

StateEstimator::StateEstimator(const StateEstimatorParams& params)
  : params_{ params }, imu_clock_{ params.imu_clock }, gnss_clock_{ params.gnss_clock },
    recent_{ most_recent_readings, {} }, recent_fixes_{ most_recent_fixes, {} },
    lever_arm_{ params.filter.imu_mount, params.turn_time_constant },
    slope_{ slope_params(params) }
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
  if (not may_stand_still()) {
    still_since_.reset();
  } else if (not still_since_) {
    still_since_ = dated.stamp;
  }
  stands_still_ = shows_standstill();
  if (filter_) {
    tell_motion();
  } else {
    try_start();
  }
  if (not filter_) { return; }
  const double dt = imu_ ? dated.stamp - imu_->measured_at : 0.0;
  imu_ = motion_of_base_link(dated, dt);
  slope_.update(filter_->filter().base_link(), *imu_, dt);
}

void StateEstimator::receive(const control::GnssReading& fix, double arrival)
{
  gnss_clock_.observe(fix.stamp, arrival);
  auto dated = fix;
  dated.stamp = *gnss_clock_.local_time(fix.stamp);
  if (not fix_ or dated.stamp > fix_->stamp) { remember(dated); }
  if (filter_) { filter_->add(ReplayingFilter::Correction{ dated }); }
}

void StateEstimator::remember(const control::GnssReading& fix)
{
  fix_ = fix;
  const double oldest = fix.stamp - params_.standstill.fix_window;
  while (not recent_fixes_.empty() and (recent_fixes_.full() or recent_fixes_[0].stamp < oldest)) {
    recent_fixes_.pop_front();
  }
  recent_fixes_.insert(recent_fixes_.size(), fix);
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

void StateEstimator::receive_wheel_speed(const std::optional<control::Reading>& speed)
{
  wheel_speed_ = speed;
  if (not speed or not filter_ or stands_still_ or sliding_) { return; }
  if (last_slide_ and speed->measured_at < *last_slide_ + params_.wheels.wait_after_slide) { return; }
  if (not due(last_wheel_speed_used_, speed->measured_at, params_.wheels.period)) { return; }
  filter_->add(ReplayingFilter::Correction{
    WheelSpeed{ .speed = speed->value,
      .deviation = params_.wheels.noise,
      .stamp = speed->measured_at } });
  last_wheel_speed_used_ = speed->measured_at;
}

void StateEstimator::set_sliding(bool sliding)
{
  if ((sliding or sliding_) and not recent_.empty()) { last_slide_ = recent_[recent_.size() - 1].stamp; }
  sliding_ = sliding;
}

auto StateEstimator::fix_is_old() const -> bool
{
  return fix_ and recent_[recent_.size() - 1].stamp - fix_->stamp > params_.filter.wheel_aid_after;
}

auto StateEstimator::may_stand_still() const -> bool
{
  const bool wheels_turn = wheel_speed_ and std::abs(wheel_speed_->value) > 3.0 * params_.standstill.wheel_deviation;
  return held_ and not wheels_turn and not shows_speed();
}

auto StateEstimator::shows_standstill() const -> bool
{
  const auto& limits = params_.standstill;
  const auto count = recent_.size();
  if (not still_since_) { return false; }
  if (filter_ and recent_[count - 1].stamp - *still_since_ < limits.settle_time) { return false; }
  if (count < 2 or recent_[count - 1].stamp - recent_[0].stamp < limits.window) { return false; }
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

// Whether the fixes show that the vehicle moves. When the last one is old, the estimate shows it.
auto StateEstimator::shows_speed() const -> bool
{
  const auto& limits = params_.standstill;
  if (filter_ and fix_is_old()) {
    const auto base = filter_->filter().base_link();
    const double deviation = std::sqrt(base.covariance.diagonal().segment<2>(3).maxCoeff());
    const double most = std::max(limits.most_estimated_speed, limits.fix_deviations * deviation);
    return base.velocity.head<2>().norm() > most;
  }
  if (not fix_) { return false; }
  const double speed = std::hypot(fix_->velocity_east, fix_->velocity_north);
  return speed > limits.fix_deviations * fix_->velocity_deviation or mean_fix_shows_speed();
}

// Whether the mean velocity of the recent fixes is more than their noise explains.
auto StateEstimator::mean_fix_shows_speed() const -> bool
{
  Eigen::Vector2d velocity = Eigen::Vector2d::Zero();
  double variance = 0.0;
  for (std::size_t index = 0; index < recent_fixes_.size(); ++index) {
    const auto& fix = recent_fixes_[index];
    velocity += Eigen::Vector2d{ fix.velocity_east, fix.velocity_north };
    variance += fix.velocity_deviation * fix.velocity_deviation;
  }
  return velocity.norm() > params_.standstill.fix_deviations * std::sqrt(variance);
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

auto StateEstimator::motion_of_base_link(const control::RawImuReading& reading, double dt) -> control::ImuReading
{
  const auto& filter = filter_->filter();
  const auto& state = filter.state();
  const auto& mount = params_.filter.imu_mount;
  const Eigen::Matrix3d to_unit = mount.linear().transpose();
  const Eigen::Vector3d gravity = state.attitude.transpose() * Eigen::Vector3d{ 0.0, 0.0, -control::standard_gravity };
  auto motion = reading;
  motion.specific_force += to_unit * (gravity - state.accelerometer_bias);
  Eigen::Vector3d angular_rate = mount.linear() * motion.angular_rate - state.gyro_bias;
  angular_rate.z() /= 1.0 + state.gyro_scale;
  motion.angular_rate = to_unit * angular_rate;
  // With gravity in it, the force is the acceleration.
  const auto base = lever_arm_.update(motion, dt);

  const auto bias_deviation = [&](int part) {
    return std::sqrt(filter.covariance().diagonal().segment<3>(part).maxCoeff());
  };
  const control::MountedImuDeviations deviations{
    .acceleration =
      std::hypot(params_.filter.acceleration.white, bias_deviation(NavigationFilter::accelerometer_bias_index)),
    .angular_rate = std::hypot(params_.filter.angular_rate.white, bias_deviation(NavigationFilter::gyro_bias_index))
  };
  const double turn_deviation =
    control::YawAccelerationFilter{ params_.turn_time_constant }.deviation(params_.filter.angular_rate.white, dt);
  return { .longitudinal_acceleration = base.specific_force.x(),
    .lateral_acceleration = base.specific_force.y(),
    .yaw_rate = base.angular_rate.z(),
    .yaw_acceleration = base.yaw_acceleration,
    .lateral_lag = params_.turn_time_constant,
    .longitudinal_gravity = gravity.x(),
    .lateral_gravity = gravity.y(),
    .normal_gravity = -gravity.z(),
    .measured_at = reading.stamp,
    .deviations = control::base_link_deviations(mount, deviations, turn_deviation) };
}

auto StateEstimator::estimate() const -> std::optional<control::StateEstimate>
{
  if (not filter_) { return std::nullopt; }
  const auto& filter = filter_->filter();
  const auto base = filter.base_link();
  auto estimate = filter.estimate();
  estimate.slope = slope_.slope(base);
  estimate.slope_trend = slope_.trend(base);
  return estimate;
}

}// namespace estimation
