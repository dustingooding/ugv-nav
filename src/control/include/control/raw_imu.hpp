#pragma once

#include <optional>

#include <Eigen/Geometry>

#include "control/imu_mount.hpp"
#include "control/tilt_filter.hpp"
#include "control/vehicle_state.hpp"

namespace control {

// What an inertial unit reads, in its own axes: the specific force (the acceleration minus gravity) [m/s²] and the
// angular rate [rad/s], stamped on the unit's clock [s].
struct RawImuReading
{
  Eigen::Vector3d specific_force{ Eigen::Vector3d::Zero() };
  Eigen::Vector3d angular_rate{ Eigen::Vector3d::Zero() };
  double stamp{};
};

struct RawImuAdapterSettings
{
  Eigen::Isometry3d mount{ Eigen::Isometry3d::Identity() };// the pose of the unit in base_link
  MountedImuDeviations deviations{};// of each axis of the unit
  double yaw_acceleration_time_constant{};// [s] see YawAccelerationFilter
  double tilt_time_constant{};// [s] see TiltFilter
};

// Gives the IMU reading of base_link from the raw readings of a unit at its mount. Each reading turns into the axes of
// base_link, and the lever arm of the mount comes off with the filtered yaw acceleration. The tilt filter gives
// gravity, which comes off the specific force; its parts along, across and normal to the body are the gravity terms.
// The tilt cannot tell the slope of the ground from the pitch and roll of the body on its suspension.
class RawImuAdapter
{
public:
  explicit RawImuAdapter(const RawImuAdapterSettings& settings);

  // `motion`: the acceleration of base_link from another source, when it can be trusted (see TiltFilter).
  auto update(const RawImuReading& reading, const std::optional<PlanarMotion>& motion) -> ImuReading;

  void reset();

private:
  RawImuAdapterSettings settings_;
  YawAccelerationFilter yaw_acceleration_;
  TiltFilter tilt_;
  std::optional<double> last_stamp_;
};

}// namespace control
