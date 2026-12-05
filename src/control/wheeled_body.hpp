#pragma once

#include <span>
#include <vector>

#include <Eigen/Dense>

#include "control/terrain.hpp"
#include "control/tire.hpp"
#include "control/vehicle_body.hpp"
#include "control/vehicle_state.hpp"

namespace control {

// A rigid body on the terrain surface, carried by torque-driven wheels. `base_link` is the reference point of the body.
// Its velocity lies in the tangent plane of the surface.
struct WheeledBodyState
{
  Eigen::Vector3d position;// of base_link, on the surface (map frame)
  Eigen::Vector3d velocity;// of base_link
  double yaw{};
  double yaw_rate{};
  std::vector<WheelState> wheels;
};

auto make_wheeled_body_state(const Terrain& terrain, const VehicleState& pose, std::size_t wheel_count)
  -> WheeledBodyState;
auto to_pose(const WheeledBodyState& state, const Terrain& terrain) -> VehicleState;
// The velocity of base_link along its heading in the surface, and across it (positive left).
auto forward_speed(const WheeledBodyState& state, const Terrain& terrain) -> double;
auto lateral_slip(const WheeledBodyState& state, const Terrain& terrain) -> double;

// The planar mass properties of the body, in the x-y plane of base_link.
struct BodyGeometry
{
  Eigen::Vector2d center_of_mass{ Eigen::Vector2d::Zero() };
  double yaw_radius_squared{ 1.0 };// [m²] yaw inertia per unit mass
  Eigen::Vector2d imu{ Eigen::Vector2d::Zero() };
};

// One wheel contact (or one axle, as one lumped wheel) for one step.
struct WheelInput
{
  Eigen::Vector2d position{ Eigen::Vector2d::Zero() };// the contact in the x-y plane of base_link
  double steer{};// angle of the wheel heading from the x axis of base_link, positive left
  double torque{};// drive (positive) or brake (negative), as a tire force per unit mass of the vehicle
  double load{};// normal load per unit mass of the vehicle
  double traction_coefficient{};// μ of the ground under the wheel
  double rolling_resistance{};// C_rr of the ground under the wheel
  double inertia_ratio{ 0.05 };// rotating mass of the wheel, as a fraction of the vehicle mass
};

// How a wheel meets the ground after a step:
// - grips: its tire carries its torque and the lateral force that its contact needs.
// - slides: its wheels roll, but its tire cannot carry the lateral force, for example in a turn past its grip.
// - spins: drive that its tire cannot pass turns its wheels faster than the ground.
// - locks: braking that its tire cannot pass slows its wheels below the ground speed.
enum class ContactMode
{
  grips,
  slides,
  spins,
  locks,
};

struct WheeledBodyStep
{
  std::vector<TireForce> tire_forces;// for each wheel, along and across its heading
  std::vector<ContactMode> contact_modes;// for each wheel
  double drive{};// the sum of the tire forces along the wheel headings
  double longitudinal_force{};// the sum of the ground forces along the x axis of base_link, with rolling resistance
  double net_acceleration{};// change in forward speed of base_link per second
  ImuReading imu{};
};

// One step of the body on the surface. Forces are per unit mass: gravity in the surface plane and drag act at the
// center of mass; the tire forces and rolling resistance act at the wheel contacts.
// - Grip: a wheel grips while its torque, together with the lateral force that leaves its contact no velocity across
//   the wheel heading, fits in its friction circle (μ times its load). One solve gives the lateral forces of all
//   gripping wheels together, through the mass and yaw inertia of the body.
// - Slide: a wheel that cannot grip slides. `traction` gives its force from the slip along and across its heading. The
//   other wheels grip with that force as a load. A sliding front axle turns the body less than its steering asks
//   (understeer). A sliding rear axle lets the body turn more (oversteer).
// - The yaw rate is a state of the body. The moments of the tire forces about the center of mass change it.
// - base_link moves forward only, at most at `max_speed`.
// `body` gives the drag and the mass. The wheels give the ground under them.
auto step_wheeled_body(WheeledBodyState& state,
  std::span<const WheelInput> wheels,
  const BodyGeometry& geometry,
  const Terrain& terrain,
  const VehicleBody& body,
  const TractionCurve& traction,
  double max_speed,
  double dt) -> WheeledBodyStep;

}// namespace control
