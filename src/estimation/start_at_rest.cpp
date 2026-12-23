#include "estimation/start_at_rest.hpp"

#include <cmath>

#include <Eigen/Geometry>

namespace estimation {

auto start_at_rest(const NavigationFilterParams& params,
  const Eigen::Vector3d& specific_force,
  const control::GnssReading& fix,
  const CompassReading& compass) -> NavigationStart
{
  constexpr double wide_position{ 10.0 };// times the deviation of the fix
  constexpr double wide_velocity{ 0.1 };// [m/s]
  constexpr double wide_tilt{ 0.1 };// [rad]
  constexpr double wide_yaw{ 1.0 };// [rad]

  // At rest the accelerometer reads the push of the ground, which points up.
  const Eigen::Vector3d up = params.imu_mount.linear() * specific_force;
  const double roll = std::atan2(up.y(), up.z());
  const double pitch = std::atan2(-up.x(), std::hypot(up.y(), up.z()));
  const Eigen::Matrix3d attitude =
    (Eigen::AngleAxisd{ compass.yaw, Eigen::Vector3d::UnitZ() } * Eigen::AngleAxisd{ pitch, Eigen::Vector3d::UnitY() }
      * Eigen::AngleAxisd{ roll, Eigen::Vector3d::UnitX() })
      .toRotationMatrix();
  const Eigen::Vector3d antenna{ fix.x, fix.y, fix.vertical ? fix.vertical->z : 0.0 };
  return { .time = fix.stamp,
    .position = antenna - attitude * params.antenna,
    .attitude = attitude,
    .position_deviation = wide_position * fix.position_deviation,
    .velocity_deviation = wide_velocity,
    .tilt_deviation = wide_tilt,
    .yaw_deviation = wide_yaw };
}

}// namespace estimation
