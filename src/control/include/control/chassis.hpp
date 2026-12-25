#pragma once

#include <vector>

#include <Eigen/Dense>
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

// How the body pitches and rolls on its suspension: in a steady acceleration, by the gradient times the acceleration
// (forward acceleration lifts the nose; a turn to the left rolls the body to the right), and toward it as a second-order
// response. The simulation's sensors read it; the plant's tire loads do not use it.
struct SuspensionResponse
{
  double pitch_gradient{ 0.004 };// [rad per m/s²]
  double roll_gradient{ 0.008 };// [rad per m/s²]
  double frequency{ 1.5 };// [Hz] the natural frequency of the body on its suspension
  double damping{ 0.4 };// the damping ratio

  auto operator==(const SuspensionResponse&) const -> bool = default;
};

// How much tires that grip still slip, as the state estimator assumes. A skid-steer scrubs its tires in a turn and slips
// more.
struct GrippingSlip
{
  double side{ 0.1 };// [m/s per m/s²] the speed to the side for each unit of side force per mass
  double wheel{ 0.015 };// the standard deviation of the slip along the vehicle, a fraction of the speed

  auto operator==(const GrippingSlip&) const -> bool = default;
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
  // The phase center of the GNSS antenna, with the axes of base_link.
  Eigen::Isometry3d gnss_antenna{ pose_at(1.4, 0.0, 1.9) };
  // The body's outline on the ground: a polygon in the x-y plane of base_link, in order around it [m].
  std::vector<Eigen::Vector2d> outline{ { -1.0, -0.95 }, { 3.7, -0.95 }, { 3.7, 0.95 }, { -1.0, 0.95 } };
  SuspensionResponse suspension{};
  GrippingSlip slip{};
};

// [kg·m²] Moment of inertia about the z axis of `base_link` through the center of mass.
auto yaw_inertia(const Chassis& chassis) -> double;

// The points where the tires of each axle touch the ground: at the middle of each axle, and under each wheel.
struct Axles
{
  Eigen::Isometry3d front{ pose_at(2.7, 0.0, 0.0) };
  Eigen::Isometry3d rear{ Eigen::Isometry3d::Identity() };
  Eigen::Isometry3d front_left{ pose_at(2.7, 0.8, 0.0) };
  Eigen::Isometry3d front_right{ pose_at(2.7, -0.8, 0.0) };
  Eigen::Isometry3d rear_left{ pose_at(0.0, 0.8, 0.0) };
  Eigen::Isometry3d rear_right{ pose_at(0.0, -0.8, 0.0) };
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

// The ground patch of each side: a pose at the middle of the patch, and the length of the patch along the x axis of
// `base_link`.
struct Sides
{
  Eigen::Isometry3d left{ pose_at(0.0, 0.6, 0.0) };
  Eigen::Isometry3d right{ pose_at(0.0, -0.6, 0.0) };
  double contact_length{ 1.2 };// [m]
};

// Distance between the middles of the side patches along the y axis of `base_link`.
auto track_width(const Sides& sides) -> double;

// The normal load on the front half and the rear half of each side, per unit mass of the vehicle.
struct SideLoads
{
  AxlePair left;
  AxlePair right;
};

// The normal load under each half of each side. Each half carries its load at its middle, a quarter of the patch
// length from the middle of the patch.
// - `normal_gravity`: the gravity that pushes the vehicle onto the ground. The sides share it by the position of the
//   center of mass between them, and the halves by its position between their middles.
// - `ground_force`: the sum of the ground forces on the sides, in the x-y plane of `base_link`, per unit mass. A force
//   to the left moves load to the right side. A forward force moves load to the rear halves.
// A side or a half never carries less than zero load.
auto side_loads(const Chassis& chassis, const Sides& sides, double normal_gravity, const Eigen::Vector2d& ground_force)
  -> SideLoads;

}// namespace control
