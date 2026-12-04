#pragma once

#include <optional>

#include <Eigen/Dense>

#include "control/terrain.hpp"
#include "control/tire.hpp"
#include "control/vehicle_body.hpp"
#include "control/vehicle_state.hpp"

namespace control {

// Orthonormal frame of the ground below the vehicle, in the east-north-up axes of the map: the surface normal, the
// heading projected into the surface, and the left direction.
struct ContactFrame
{
  Eigen::Vector3d normal;
  Eigen::Vector3d forward;
  Eigen::Vector3d left;
};

auto contact_frame(const Terrain& terrain, double x, double y, double yaw) -> ContactFrame;

// A point mass on the terrain surface: its position (z = terrain height), its velocity in the tangent plane, and the
// heading of the body (the map-frame yaw of its wheels or tracks).
struct ContactState
{
  Eigen::Vector3d position;
  Eigen::Vector3d velocity;
  double yaw{};
  double wheel_speed{};// surface speed of the driven wheels or tracks along the heading
  bool wheels_slipping{};// true when torque-driven wheels spin or lock
};

auto make_contact_state(const Terrain& terrain, const VehicleState& pose) -> ContactState;
// Speed along the heading in the surface (positive forward), and the slip velocity across it (positive left).
auto forward_speed(const ContactState& state, const Terrain& terrain) -> double;
auto lateral_slip(const ContactState& state, const Terrain& terrain) -> double;
auto to_pose(const ContactState& state, const Terrain& terrain) -> VehicleState;

// The drive command for one step, and the yaw rate of the body. The drive is either a wheel torque, as a tire force per
// unit mass, or a track speed (a velocity-controlled track drive).
struct ContactInput
{
  double drive{};
  std::optional<double> forward_speed{};
  double yaw_rate{};
  // Steered wheels turn the body only as fast as their cornering force can turn its velocity. Past the grip, the
  // vehicle understeers.
  bool steered{};
};

struct ContactStep
{
  double drive{};// longitudinal tire force per unit mass that the ground transmitted
  double net_acceleration{};// change in forward speed per second
  ImuReading imu{};
};

// One step of the point mass on the surface. All forces are per unit mass, as vectors: gravity, the normal reaction,
// rolling resistance (∝ normal load), drag, and the tire force in the contact plane.
// - Grip: the tires grip while the drive, together with the lateral force that cancels the slip across the heading,
//   fits in the friction cone μN. The mass then follows its heading. The wheels or tracks turn faster than the ground
//   speed by the slip that the drive needs on the `traction` curve, or slower when the drive brakes.
// - Slide: when the force is larger than the friction cone, the tires slide. `traction` gives the force from the slip
//   along and across the heading. The wheels spin or lock, or the vehicle slides in a turn or on a side slope.
// - The mass moves forward only, at most at `max_speed` along the heading. The brakes or the drive hold it on a slope.
// `body` is the surface-effective body: it includes the grip and rolling resistance of the ground below it.
auto step_contact(ContactState& state,
  const ContactInput& input,
  const Terrain& terrain,
  const VehicleBody& body,
  const TractionCurve& traction,
  double max_speed,
  double dt) -> ContactStep;

}// namespace control
