#include "sim/gnss_receiver.hpp"

#include <cmath>

#include "control/angles.hpp"

namespace sim {

namespace {
  constexpr std::array fixes{ control::GnssFix::code_only, control::GnssFix::rtk_float, control::GnssFix::rtk_fixed };
}// namespace

GnssReceiver::GnssReceiver(const control::GnssSpec& spec, const Eigen::Isometry3d& antenna, std::uint32_t seed)
  : spec_{ spec }, antenna_{ antenna.translation().head<2>() }, seed_{ seed }, clock_{ spec.clock }
{
  start();
}

void GnssReceiver::start()
{
  stream_.emplace(spec_.timing, seed_);
  processes_.clear();
  std::uint32_t channel_seed = seed_;
  for (const auto fix : fixes) {
    const auto& fix_errors = errors(fix);
    processes_.push_back({ .channels = { ErrorProcess{ fix_errors.position, ++channel_seed },
                             ErrorProcess{ fix_errors.position, ++channel_seed },
                             ErrorProcess{ fix_errors.velocity, ++channel_seed },
                             ErrorProcess{ fix_errors.velocity, ++channel_seed } } });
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
  const Eigen::Vector2d position = Eigen::Vector2d{ truth.x, truth.y } + heading * antenna_;
  const Eigen::Vector2d body_velocity =
    Eigen::Vector2d{ truth.speed, lateral_velocity } + yaw_rate * Eigen::Vector2d{ -antenna_.y(), antenna_.x() };
  const Eigen::Vector2d velocity = heading * body_velocity;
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
  const control::GnssReading reading{ .x = channels[0].read(position.x(), dt) + jump.x(),
    .y = channels[1].read(position.y(), dt) + jump.y(),
    .velocity_east = channels[2].read(velocity.x(), dt),
    .velocity_north = channels[3].read(velocity.y(), dt),
    .fix = fix,
    .position_deviation = control::steady_deviation(fix_errors.position),
    .velocity_deviation = control::steady_deviation(fix_errors.velocity),
    .stamp = clock_.stamp(time) };
  if (not outage) { stream_->push(reading, time); }
}

auto GnssReceiver::arrived(double time) -> std::vector<control::GnssReading>
{
  std::vector<control::GnssReading> readings;
  for (auto& sample : stream_->arrived(time)) { readings.push_back(sample.value); }
  return readings;
}

}// namespace sim
