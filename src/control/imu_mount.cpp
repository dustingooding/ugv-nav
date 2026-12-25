#include "control/imu_mount.hpp"

#include <algorithm>
#include <cmath>

namespace control {

auto at_mount(const ImuReading& at_mount_point, const Eigen::Isometry3d& mount) -> MountedImuReading
{
  const Eigen::Matrix3d to_imu = mount.linear().transpose();
  return { .acceleration =
             to_imu * Eigen::Vector3d{ at_mount_point.longitudinal_acceleration, at_mount_point.lateral_acceleration, 0.0 },
    .angular_rate = to_imu * Eigen::Vector3d{ 0.0, 0.0, at_mount_point.yaw_rate },
    .longitudinal_gravity = at_mount_point.longitudinal_gravity,
    .lateral_gravity = at_mount_point.lateral_gravity,
    .normal_gravity = at_mount_point.normal_gravity };
}

auto to_base_link(const MountedImuReading& reading, const Eigen::Isometry3d& mount, double yaw_acceleration)
  -> ImuReading
{
  const Eigen::Matrix3d to_base = mount.linear();
  const Eigen::Vector3d rate = to_base * reading.angular_rate;
  const Eigen::Vector3d angular_acceleration{ 0.0, 0.0, yaw_acceleration };
  const Eigen::Vector3d lever = mount.translation();
  const Eigen::Vector3d acceleration =
    to_base * reading.acceleration - angular_acceleration.cross(lever) - rate.cross(rate.cross(lever));
  return { .longitudinal_acceleration = acceleration.x(),
    .lateral_acceleration = acceleration.y(),
    .yaw_rate = rate.z(),
    .yaw_acceleration = yaw_acceleration,
    .longitudinal_gravity = reading.longitudinal_gravity,
    .lateral_gravity = reading.lateral_gravity,
    .normal_gravity = reading.normal_gravity };
}

auto base_link_deviations(const Eigen::Isometry3d& mount,
  const MountedImuDeviations& at_mount,
  double yaw_acceleration_deviation) -> ImuDeviations
{
  const Eigen::Vector3d lever = mount.translation();
  return { .longitudinal_acceleration = std::hypot(at_mount.acceleration, yaw_acceleration_deviation * lever.y()),
    .lateral_acceleration = std::hypot(at_mount.acceleration, yaw_acceleration_deviation * lever.x()),
    .yaw_rate = at_mount.angular_rate,
    .yaw_acceleration = yaw_acceleration_deviation };
}

// The output is (y_k − f_{k−1}) / (τ + dt), with f the low-pass state of gain g = dt / (τ + dt). For white noise of
// variance σ², f has the variance σ²·g / (2 − g), and y_k is independent of f_{k−1}.
auto YawAccelerationFilter::deviation(double yaw_rate_deviation, double dt) const -> double
{
  if (dt <= 0.0) { return 0.0; }
  const double gain = dt / (time_constant_ + dt);
  return yaw_rate_deviation * std::sqrt(2.0 / (2.0 - gain)) / (time_constant_ + dt);
}

auto YawAccelerationFilter::update(double yaw_rate, double dt) -> double
{
  if (not filtered_ or dt <= 0.0) {
    filtered_ = yaw_rate;
    return 0.0;
  }
  const double previous = *filtered_;
  *filtered_ += (yaw_rate - previous) * dt / std::max(time_constant_ + dt, dt);
  return (*filtered_ - previous) / dt;
}

auto MountedImuFilter::update(const MountedImuReading& reading, const Eigen::Isometry3d& mount, double dt) -> ImuReading
{
  const double yaw_rate = (mount.linear() * reading.angular_rate).z();
  auto motion = to_base_link(reading, mount, yaw_acceleration_.update(yaw_rate, dt));
  const double lever_arm_part = motion.yaw_acceleration * mount.translation().x();
  const double unit_acceleration = motion.lateral_acceleration + lever_arm_part;
  if (not filtered_lateral_ or dt <= 0.0) {
    filtered_lateral_ = unit_acceleration;
  } else {
    *filtered_lateral_ += (unit_acceleration - *filtered_lateral_) * dt / (time_constant_ + dt);
  }
  motion.lateral_acceleration = *filtered_lateral_ - lever_arm_part;
  motion.lateral_lag = time_constant_;
  return motion;
}

void MountedImuFilter::reset()
{
  yaw_acceleration_.reset();
  filtered_lateral_.reset();
}

}// namespace control
