#pragma once

#include <optional>

#include <Eigen/Geometry>

#include "control/vehicle_state.hpp"

namespace control {

// What an inertial unit at its mount reports, as a navigation filter gives it, in the axes of the IMU:
// - the acceleration of the mount point, with gravity removed [m/s²],
// - the angular rate [rad/s], and
// - from the attitude, the gravity terms of base_link (see ImuReading).
struct MountedImuReading
{
  Eigen::Vector3d acceleration{ Eigen::Vector3d::Zero() };
  Eigen::Vector3d angular_rate{ Eigen::Vector3d::Zero() };
  double longitudinal_gravity{};
  double lateral_gravity{};
  double normal_gravity{ standard_gravity };
};

// What an IMU at `mount` (a pose in base_link) reads: `at_mount_point` is the planar acceleration of the mount point
// and the yaw rate, in the axes of base_link. The reading turns into the axes of the IMU.
auto at_mount(const ImuReading& at_mount_point, const Eigen::Isometry3d& mount) -> MountedImuReading;

// The motion of base_link from a reading at `mount` (the measurement path's own copy of the mount pose). The reading
// turns into the axes of base_link. Then the lever arm r of the mount comes off: a = a_mount − α × r − ω × (ω × r), with
// α the yaw acceleration (see YawAccelerationFilter).
auto to_base_link(const MountedImuReading& reading, const Eigen::Isometry3d& mount, double yaw_acceleration)
  -> ImuReading;

// The standard deviation of each axis of an inertial unit at its mount: acceleration [m/s²] and angular rate [rad/s].
struct MountedImuDeviations
{
  double acceleration{};
  double angular_rate{};
};

// The deviations of the motion of base_link (see to_base_link) from the deviations of a unit at `mount` and the
// deviation of the yaw acceleration. The lever arm r of the mount adds the yaw acceleration deviation times r_y to the
// longitudinal acceleration and times r_x to the lateral acceleration.
auto base_link_deviations(const Eigen::Isometry3d& mount,
  const MountedImuDeviations& at_mount,
  double yaw_acceleration_deviation) -> ImuDeviations;

// The yaw acceleration from the gyro yaw rate: the derivative of the yaw rate through a first-order low-pass filter
// with `time_constant`. A raw derivative of a noisy gyro is mostly noise.
class YawAccelerationFilter
{
public:
  explicit YawAccelerationFilter(double time_constant) : time_constant_{ time_constant } {}

  // Returns the yaw acceleration after a reading `yaw_rate`, `dt` after the last one.
  auto update(double yaw_rate, double dt) -> double;
  // The standard deviation of the output for white gyro noise of `yaw_rate_deviation`, with readings `dt` apart.
  [[nodiscard]] auto deviation(double yaw_rate_deviation, double dt) const -> double;
  void reset() { filtered_.reset(); }

private:
  double time_constant_;
  std::optional<double> filtered_;
};

// The motion of base_link from the samples of a unit at a mount. The yaw acceleration that removes the lever arm is
// filtered, so the lateral acceleration of the unit passes the same filter. Then a change of the yaw rate leaves the
// lateral acceleration of base_link completely. The yaw rate and the longitudinal acceleration are those of the last
// sample: the yaw rate shows the lag (see ImuReading::lateral_lag), and the drive sensors have none.
class MountedImuFilter
{
public:
  explicit MountedImuFilter(double time_constant)
    : time_constant_{ time_constant }, yaw_acceleration_{ time_constant }
  {}

  // `mount` is the pose of the unit in base_link, and `dt` [s] the time since the last reading.
  auto update(const MountedImuReading& reading, const Eigen::Isometry3d& mount, double dt) -> ImuReading;
  void reset();

private:
  double time_constant_;
  YawAccelerationFilter yaw_acceleration_;
  std::optional<double> filtered_lateral_;// [m/s²]
};

}// namespace control
