#include "control/raw_imu.hpp"

namespace control {

void LeverArmFilter::reset() { filtered_rate_.reset(); }

auto LeverArmFilter::update(const RawImuReading& reading, double dt) -> BaseLinkMotion
{
  const Eigen::Vector3d rate = mount_.linear() * reading.angular_rate;
  const Eigen::Vector3d lever = mount_.translation();
  const Eigen::Vector3d force = mount_.linear() * reading.specific_force - rate.cross(rate.cross(lever));
  Eigen::Vector3d angular_acceleration = Eigen::Vector3d::Zero();
  if (not filtered_rate_ or dt <= 0.0) {
    filtered_rate_ = rate;
    filtered_force_ = force;
  } else {
    const double gain = dt / (time_constant_ + dt);
    const Eigen::Vector3d change = gain * (rate - *filtered_rate_);
    angular_acceleration = change / dt;
    *filtered_rate_ += change;
    filtered_force_ += gain * (force - filtered_force_);
  }
  return { .specific_force = filtered_force_ - angular_acceleration.cross(lever),
    .angular_rate = rate,
    .yaw_acceleration = angular_acceleration.z() };
}

RawImuAdapter::RawImuAdapter(const RawImuAdapterSettings& settings)
  : settings_{ settings }, yaw_acceleration_{ settings.yaw_acceleration_time_constant },
    lever_arm_{ settings.mount, settings.yaw_acceleration_time_constant },
    tilt_{ settings.tilt_time_constant }
{}

void RawImuAdapter::reset()
{
  lever_arm_.reset();
  tilt_.reset();
  last_stamp_.reset();
}

auto RawImuAdapter::update(const RawImuReading& reading, const std::optional<PlanarMotion>& motion) -> ImuReading
{
  const double dt = last_stamp_ ? reading.stamp - *last_stamp_ : 0.0;
  last_stamp_ = reading.stamp;
  const auto motion_of_base = lever_arm_.update(reading, dt);
  tilt_.update(motion_of_base.specific_force, motion_of_base.angular_rate, motion, dt);
  const Eigen::Vector3d gravity = *tilt_.gravity();
  const Eigen::Vector3d acceleration = motion_of_base.specific_force + gravity;
  return { .longitudinal_acceleration = acceleration.x(),
    .lateral_acceleration = acceleration.y(),
    .yaw_rate = motion_of_base.angular_rate.z(),
    .yaw_acceleration = motion_of_base.yaw_acceleration,
    .lateral_lag = settings_.yaw_acceleration_time_constant,
    .longitudinal_gravity = gravity.x(),
    .lateral_gravity = gravity.y(),
    .normal_gravity = -gravity.z(),
    .measured_at = reading.stamp,
    .deviations = base_link_deviations(settings_.mount,
      settings_.deviations,
      yaw_acceleration_.deviation(settings_.deviations.angular_rate, dt)) };
}

}// namespace control
