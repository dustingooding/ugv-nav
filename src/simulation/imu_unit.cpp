#include "sim/imu_unit.hpp"

#include "control/vehicle_body.hpp"

namespace sim {

ImuUnit::ImuUnit(const control::ImuSpec& spec, const Eigen::Isometry3d& mount, std::uint32_t seed)
  : spec_{ spec }, mount_{ mount }, to_base_{ mount.linear() }, seed_{ seed }, clock_{ spec.clock }
{
  start();
}

void ImuUnit::start()
{
  stream_.emplace(spec_.timing, seed_);
  acceleration_errors_.clear();
  angular_rate_errors_.clear();
  std::uint32_t channel_seed = seed_;
  for (int axis = 0; axis < 3; ++axis) {
    acceleration_errors_.emplace_back(spec_.acceleration, ++channel_seed);
    angular_rate_errors_.emplace_back(spec_.angular_rate, ++channel_seed);
  }
  last_sample_time_.reset();
  last_motion_.reset();
}

void ImuUnit::reset() { start(); }

void ImuUnit::update(const BodyMotion& motion)
{
  if (not stream_->due(motion.time)) { return; }
  if (last_motion_) {
    const double dt = motion.time - last_motion_->time;
    const Eigen::Matrix3d& before = last_motion_->pose.linear();
    const Eigen::Vector3d turn = turn_between(before, motion.pose.linear());
    const Eigen::Vector3d half_turn = 0.5 * turn;
    const Eigen::Matrix3d middle =
      before * Eigen::AngleAxisd{ half_turn.norm(), half_turn.stableNormalized() }.toRotationMatrix();
    const Eigen::Vector3d gravity{ 0.0, 0.0, -control::standard_gravity };
    const Eigen::Vector3d acceleration =
      (motion.velocity_of(mount_.translation()) - last_motion_->velocity_of(mount_.translation())) / dt;
    sample(to_base_.transpose() * middle.transpose() * (acceleration - gravity),
      to_base_.transpose() * turn / dt,
      motion.time);
  }
  last_motion_ = motion;
}

void ImuUnit::sample(const Eigen::Vector3d& force, const Eigen::Vector3d& rate, double time)
{
  const double dt = last_sample_time_ ? time - *last_sample_time_ : 0.0;
  last_sample_time_ = time;
  control::RawImuReading reading{ .stamp = clock_.stamp(time) };
  for (int axis = 0; axis < 3; ++axis) {
    const auto index = static_cast<std::size_t>(axis);
    reading.specific_force[axis] = acceleration_errors_[index].read(force[axis], dt);
    reading.angular_rate[axis] = angular_rate_errors_[index].read(rate[axis], dt);
  }
  stream_->push(reading, time);
}

auto ImuUnit::arrived(double time) -> std::vector<control::RawImuReading>
{
  std::vector<control::RawImuReading> readings;
  for (auto& sample : arrivals(time)) { readings.push_back(sample.value); }
  return readings;
}

auto ImuUnit::arrivals(double time) -> std::vector<StreamSample<control::RawImuReading>>
{
  return stream_->arrived(time);
}

}// namespace sim
