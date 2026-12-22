#include "control/raw_imu.hpp"

namespace control {

RawImuAdapter::RawImuAdapter(const RawImuAdapterSettings& settings)
  : settings_{ settings }, yaw_acceleration_{ settings.yaw_acceleration_time_constant },
    tilt_{ settings.tilt_time_constant }
{}

void RawImuAdapter::reset()
{
  yaw_acceleration_.reset();
  tilt_.reset();
  last_stamp_.reset();
}

auto RawImuAdapter::update(const RawImuReading& reading, const std::optional<PlanarMotion>& motion) -> ImuReading
{
  const double dt = last_stamp_ ? reading.stamp - *last_stamp_ : 0.0;
  last_stamp_ = reading.stamp;
  const Eigen::Matrix3d to_base = settings_.mount.linear();
  const Eigen::Vector3d rate = to_base * reading.angular_rate;
  const double yaw_acceleration = yaw_acceleration_.update(rate.z(), dt);
  const Eigen::Vector3d angular_acceleration{ 0.0, 0.0, yaw_acceleration };
  const Eigen::Vector3d lever = settings_.mount.translation();
  const Eigen::Vector3d specific_force =
    to_base * reading.specific_force - angular_acceleration.cross(lever) - rate.cross(rate.cross(lever));
  tilt_.update(specific_force, rate, motion, dt);
  const Eigen::Vector3d gravity = *tilt_.gravity();
  const Eigen::Vector3d acceleration = specific_force + gravity;
  return { .longitudinal_acceleration = acceleration.x(),
    .lateral_acceleration = acceleration.y(),
    .yaw_rate = rate.z(),
    .yaw_acceleration = yaw_acceleration,
    .longitudinal_gravity = gravity.x(),
    .lateral_gravity = gravity.y(),
    .normal_gravity = -gravity.z(),
    .measured_at = reading.stamp,
    .deviations = base_link_deviations(settings_.mount,
      settings_.deviations,
      yaw_acceleration_.deviation(settings_.deviations.angular_rate, dt)) };
}

}// namespace control
