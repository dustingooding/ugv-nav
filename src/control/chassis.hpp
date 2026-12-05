#pragma once

#include <Eigen/Geometry>

namespace control {

// A pose in `base_link` at the given position, with the axes of `base_link`.
inline auto pose_at(double x, double y, double z) -> Eigen::Isometry3d
{
  return Eigen::Isometry3d{ Eigen::Translation3d{ x, y, z } };
}

// A value for each axle.
struct AxlePair
{
  double front{};
  double rear{};

  auto operator==(const AxlePair&) const -> bool = default;
};

// Mass properties and sensor mounts of a vehicle, as poses in `base_link`. `base_link` lies on the ground below the
// middle of the rear axle: x forward, y left, z up. The mass is in `VehicleBody`.
struct Chassis
{
  // The axes of this frame are the axes of `inertia`.
  Eigen::Isometry3d center_of_mass{ pose_at(1.35, 0.0, 0.6) };
  Eigen::Matrix3d inertia{ Eigen::Vector3d{ 550.0, 2'300.0, 2'500.0 }.asDiagonal() };// [kg·m²] about the center of mass
  // Ahead of the rear axle and above it, with the axes of base_link. The measurement path takes the reading to
  // base_link (see to_base_link).
  Eigen::Isometry3d imu{ pose_at(1.2, 0.0, 0.8) };
};

// [kg·m²] Moment of inertia about the z axis of `base_link` through the center of mass.
auto yaw_inertia(const Chassis& chassis) -> double;

// The points where the tires of each axle touch the ground, at the middle of the axle.
struct Axles
{
  Eigen::Isometry3d front{ pose_at(2.7, 0.0, 0.0) };
  Eigen::Isometry3d rear{ Eigen::Isometry3d::Identity() };
};

// Distance between the axle contacts along the x axis of `base_link`.
auto wheelbase(const Axles& axles) -> double;

// The normal load on each axle, per unit mass of the vehicle:
// - `normal_gravity`: the gravity that pushes the vehicle onto the ground. The axles share it by the position of the
//   center of mass between them.
// - `longitudinal_force`: the sum of the tire forces along the x axis of `base_link`, per unit mass. The tire forces act
//   at the ground, below the center of mass, so a forward force moves load to the rear axle and a braking force moves
//   load to the front axle.
// An axle never carries less than zero load.
auto axle_loads(const Chassis& chassis, const Axles& axles, double normal_gravity, double longitudinal_force) -> AxlePair;

}// namespace control
