#include "sim/gnss_receiver.hpp"

#include <cmath>

#include "control/angles.hpp"

namespace sim {

namespace {
  constexpr std::array fixes{ control::GnssFix::code_only, control::GnssFix::rtk_float, control::GnssFix::rtk_fixed };

  // The satellites are all above the receiver, so the height is less exact than the horizontal position.
  constexpr double vertical_ratio{ 1.5 };

  auto scaled(control::ErrorModel error, double ratio) -> control::ErrorModel
  {
    error.white *= ratio;
    error.bias *= ratio;
    error.random_walk *= ratio;
    error.markov_deviation *= ratio;
    return error;
  }
}// namespace

GnssReceiver::GnssReceiver(const control::GnssSpec& spec, const Eigen::Isometry3d& antenna, std::uint32_t seed)
  : spec_{ spec }, antenna_{ antenna.translation() }, seed_{ seed }, clock_{ spec.clock }
{
  start();
}

void GnssReceiver::start()
{
  stream_.emplace(spec_.timing, seed_);
  processes_.clear();
  std::uint32_t channel_seed = seed_;
  std::uint32_t vertical_seed = seed_ + 100;
  for (const auto fix : fixes) {
    const auto& fix_errors = errors(fix);
    processes_.push_back({ .channels = { ErrorProcess{ fix_errors.position, ++channel_seed },
                             ErrorProcess{ fix_errors.position, ++channel_seed },
                             ErrorProcess{ fix_errors.velocity, ++channel_seed },
                             ErrorProcess{ fix_errors.velocity, ++channel_seed },
                             ErrorProcess{ scaled(fix_errors.position, vertical_ratio), ++vertical_seed },
                             ErrorProcess{ scaled(fix_errors.velocity, vertical_ratio), ++vertical_seed } } });
  }
  last_yaw_.reset();
  last_time_ = 0.0;
  last_sample_time_.reset();
}

void GnssReceiver::reset()
{
  start();
  faults_.clear();
}

auto GnssReceiver::errors(control::GnssFix fix) const -> const control::GnssFixErrors&
{
  switch (fix) {
  case control::GnssFix::rtk_fixed:
    return spec_.rtk_fixed;
  case control::GnssFix::rtk_float:
    return spec_.rtk_float;
  case control::GnssFix::code_only:
    break;
  }
  return spec_.code_only;
}

auto GnssReceiver::processes(control::GnssFix fix) -> FixProcesses&
{
  return processes_[static_cast<std::size_t>(std::ranges::find(fixes, fix) - fixes.begin())];
}

void GnssReceiver::update(const control::VehicleState& truth, double lateral_velocity, double time)
{
  double yaw_rate = 0.0;
  if (last_yaw_ and time > last_time_) { yaw_rate = control::wrap_angle(truth.yaw - *last_yaw_) / (time - last_time_); }
  last_yaw_ = truth.yaw;
  last_time_ = time;
  const Eigen::Rotation2Dd heading{ truth.yaw };
  const Eigen::Vector2d position = Eigen::Vector2d{ truth.x, truth.y } + heading * antenna_.head<2>();
  const Eigen::Vector2d body_velocity =
    Eigen::Vector2d{ truth.speed, lateral_velocity } + yaw_rate * Eigen::Vector2d{ -antenna_.y(), antenna_.x() };
  const Eigen::Vector2d velocity = heading * body_velocity;
  sample({ position.x(), position.y(), 0.0 }, { velocity.x(), velocity.y(), 0.0 }, false, time);
}

void GnssReceiver::update(const BodyMotion& motion)
{
  sample(motion.pose * antenna_, motion.velocity_of(antenna_), true, motion.time);
}

void GnssReceiver::sample(const Eigen::Vector3d& position,
  const Eigen::Vector3d& velocity,
  bool with_vertical,
  double time)
{
  if (not stream_->due(time)) { return; }

  const double dt = last_sample_time_ ? time - *last_sample_time_ : 0.0;
  last_sample_time_ = time;
  auto fix = spec_.fix;
  Eigen::Vector2d jump = Eigen::Vector2d::Zero();
  bool outage = false;
  for (const auto& fault : faults_) {
    if (time < fault.start or time >= fault.end) { continue; }
    switch (fault.kind) {
    case GnssFaultKind::jump:
      jump += fault.jump;
      break;
    case GnssFaultKind::outage:
      outage = true;
      break;
    case GnssFaultKind::fix:
      fix = fault.fix;
      break;
    }
  }
  auto& channels = processes(fix).channels;
  const auto& fix_errors = errors(fix);
  control::GnssReading reading{ .x = channels[0].read(position.x(), dt) + jump.x(),
    .y = channels[1].read(position.y(), dt) + jump.y(),
    .velocity_east = channels[2].read(velocity.x(), dt),
    .velocity_north = channels[3].read(velocity.y(), dt),
    .fix = fix,
    .position_deviation = control::steady_deviation(fix_errors.position),
    .velocity_deviation = control::steady_deviation(fix_errors.velocity),
    .stamp = clock_.stamp(time) };
  if (with_vertical) {
    reading.vertical = { .z = channels[4].read(position.z(), dt),
      .velocity_up = channels[5].read(velocity.z(), dt),
      .position_deviation = vertical_ratio * reading.position_deviation,
      .velocity_deviation = vertical_ratio * reading.velocity_deviation };
  }
  if (not outage) { stream_->push(reading, time); }
}

auto GnssReceiver::arrived(double time) -> std::vector<control::GnssReading>
{
  std::vector<control::GnssReading> readings;
  for (auto& sample : arrivals(time)) { readings.push_back(sample.value); }
  return readings;
}

auto GnssReceiver::arrivals(double time) -> std::vector<StreamSample<control::GnssReading>>
{
  return stream_->arrived(time);
}

}// namespace sim
