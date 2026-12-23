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
  last_ground_.reset();
  last_update_time_ = 0.0;
  ground_rate_.setZero();
}

void ImuUnit::reset() { start(); }

void ImuUnit::update(const control::MountedImuReading& truth,
  const BodyTilt& tilt,
  double time,
  const std::optional<Eigen::Matrix3d>& ground)
{
  if (ground) {
    if (last_ground_ and time > last_update_time_) {
      // The small turn of the ground frame since the last call, in its own axes.
      const Eigen::Matrix3d turn = last_ground_->transpose() * *ground;
      ground_rate_ = Eigen::Vector2d{ turn(2, 1) - turn(1, 2), turn(0, 2) - turn(2, 0) } / (2.0 * (time - last_update_time_));
    }
    last_ground_ = *ground;
    last_update_time_ = time;
  }
  if (not stream_->due(time)) { return; }
  // In the axes of base_link on the ground: the acceleration minus gravity, and the turn of the ground frame.
  const Eigen::Vector3d gravity{ truth.longitudinal_gravity, truth.lateral_gravity, -truth.normal_gravity };
  const Eigen::Vector3d ground_force = to_base_ * truth.acceleration - gravity;
  Eigen::Vector3d ground_rate = to_base_ * truth.angular_rate;
  ground_rate.head<2>() += ground_rate_;
  // The body is tilted against the ground: the readings turn into its axes, and its tilt rate adds to the turn.
  const Eigen::Matrix3d body = (Eigen::AngleAxisd(tilt.pitch, Eigen::Vector3d::UnitY())
                                * Eigen::AngleAxisd(tilt.roll, Eigen::Vector3d::UnitX()))
                                 .toRotationMatrix();
  const Eigen::Vector3d body_force = body.transpose() * ground_force;
  const Eigen::Vector3d body_rate =
    body.transpose() * ground_rate + Eigen::Vector3d{ tilt.roll_rate, tilt.pitch_rate, 0.0 };
  sample(to_base_.transpose() * body_force, to_base_.transpose() * body_rate, time);
}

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
