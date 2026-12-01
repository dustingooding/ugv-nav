#pragma once

#include <optional>

#include <Eigen/Dense>

#include "control/terrain.hpp"
#include "control/vehicle_body.hpp"
#include "control/vehicle_state.hpp"

namespace control {

// Orthonormal frame of the ground under the vehicle, in the map's east-north-up axes: the surface normal, the
// heading projected into the surface, and the left of it.
struct ContactFrame
{
  Eigen::Vector3d normal;
  Eigen::Vector3d forward;
  Eigen::Vector3d left;
};

auto contact_frame(const Terrain& terrain, double x, double y, double yaw) -> ContactFrame;

// A point mass riding the terrain surface: position on it (z = terrain height), velocity in its tangent plane, and
// the body's heading (the map-frame yaw its wheels or tracks point along).
struct ContactState
{
  Eigen::Vector3d position;
  Eigen::Vector3d velocity;
  double yaw{};
  double wheel_speed{};// surface speed of the driven wheels or tracks along the heading
  bool wheels_slipping{};// torque-driven wheels spinning or locked against the ground
};

// Force-slip curve of a tyre or track, a brush model. A force needs slip: the stiffness sets how much while the force
// is light, the same on any ground, and the curve bends over as the force nears the grip, peaking at a slip of
// 3μ/stiffness, so on slick ground sooner. Past the peak the force falls toward its sliding grip as the slip grows.
// Slips combine as their fractions of the peak slips; the slip angle is not carried (the body follows its heading
// while it grips).
struct TractionCurve
{
  double longitudinal_stiffness{ 27.0 };// force per unit normal load, per unit slip ratio (wheel minus ground speed, over the speed)
  double cornering_stiffness{ 27.0 };// force per unit normal load, per radian of slip angle
  double sliding_fraction{ 0.75 };// of the peak grip, once fully sliding
  // Rotating mass of torque-driven wheels and drivetrain, as a fraction of the vehicle's: how fast drive or braking
  // beyond the grip spins them up or locks them.
  double wheel_inertia_ratio{ 0.1 };
};

auto make_contact_state(const Terrain& terrain, const VehicleState& pose) -> ContactState;
// Speed along the heading in the surface (positive forward), and the slip velocity across it (positive left).
auto forward_speed(const ContactState& state, const Terrain& terrain) -> double;
auto lateral_slip(const ContactState& state, const Terrain& terrain) -> double;
auto to_pose(const ContactState& state, const Terrain& terrain) -> VehicleState;

// What the drive asks of the ground for one step: a wheel torque, as a tyre force per unit mass, or a speed for the
// tracks to run at (a velocity-controlled track drive), and the body's yaw rate.
struct ContactInput
{
  double drive{};
  std::optional<double> forward_speed{};
  double yaw_rate{};
  // Steered wheels turn the body only as fast as their cornering force can turn its velocity: past the grip it
  // understeers instead of spinning.
  bool steered{};
};

struct ContactStep
{
  double drive{};// longitudinal tyre force per unit mass the ground transmitted
  double net_acceleration{};// change in forward speed per second
  ImuReading imu{};
};

// One step of the point mass on the surface. Forces per unit mass, as vectors: gravity, the normal reaction, rolling
// resistance (∝ normal load) and drag, and the tyre force in the contact plane. While the force that stops all slip
// across the heading, together with the drive, fits in the friction cone μN the wheels or tracks grip: the mass
// follows its heading, and the wheels turn ahead of the ground (or tracks run ahead of it) by the slip that drive
// needs on `traction`'s curve, behind it when braking. Past it they slide, with the force given by `traction` from the slip along and across the heading, so the vehicle
// spins its wheels, locks them, or slides when cornering or a side slope asks for more grip than the ground has. The
// mass never rolls backwards (brakes or drive hold it) and never exceeds `max_speed` along the heading. `body` is
// the surface-effective body (grip and rolling resistance of the ground under it).
auto step_contact(ContactState& state,
  const ContactInput& input,
  const Terrain& terrain,
  const VehicleBody& body,
  const TractionCurve& traction,
  double max_speed,
  double dt) -> ContactStep;

}// namespace control
