#pragma once

#include <optional>
#include <span>
#include <vector>

#include <Eigen/Dense>

#include "control/terrain.hpp"
#include "control/vehicle_body.hpp"
#include "control/vehicle_state.hpp"
#include "sim/tire.hpp"
#include "sim/travel_limits.hpp"

namespace sim {

using control::ImuReading;
using control::Terrain;
using control::VehicleBody;
using control::VehicleState;

// A rigid body on the terrain surface, carried by wheels (torque-driven) or speed-held contacts (a motor holds their
// speed). `base_link` is the reference point of the body. Its velocity lies in the tangent plane of the surface.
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

// The most force that the motor of a speed-held contact can apply, per unit mass of the vehicle: along the heading of
// the contact (forward) and against it (backward). Both are positive.
struct MotorLimits
{
  double forward{};
  double backward{};
};

// One contact for one step: a wheel, one axle as one lumped wheel, or a part of the ground patch of a skid-steer side.
struct WheelInput
{
  Eigen::Vector2d position{ Eigen::Vector2d::Zero() };// the contact in the x-y plane of base_link
  double steer{};// angle of the wheel heading from the x axis of base_link, positive left
  // As a tire force per unit mass of the vehicle, along the wheel heading: drive (positive) or brake (negative) in
  // forward gear. In reverse gear, the drive is negative and the brake is positive.
  double torque{};
  double load{};// normal load per unit mass of the vehicle
  double traction_coefficient{};// μ of the ground under the wheel
  double rolling_resistance{};// C_rr of the ground under the wheel
  double inertia_ratio{ 0.05 };// rotating mass of the wheel, as a fraction of the vehicle mass
  // A speed-held contact: its drive holds its surface speed at this value (negative backward), and `torque` has no
  // effect. The ground force comes from the slip between the contact and the ground.
  std::optional<double> held_speed{};
  // The motor of a speed-held contact. When it cannot apply the force that holds the held speed, it applies its limit,
  // and the contact runs at the slip of that force. Empty: the motor holds the held speed with any force.
  std::optional<MotorLimits> motor{};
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
  double lateral_force{};// the sum of the ground forces along the y axis of base_link
  double net_acceleration{};// change in forward speed of base_link per second
  ImuReading imu{};
};

// One step of the body on the surface. Forces are per unit mass: gravity in the surface plane and drag act at the
// center of mass; the tire forces and rolling resistance act at the wheel contacts.
// - Grip: a wheel grips while its torque, together with the lateral force that leaves its contact no velocity across
//   the wheel heading, fits in its friction circle (μ times its load). A speed-held contact grips while its drive and
//   its lateral force fit in the circle. The drive moves its contact at the held speed, less the slip that the drive
//   needs. The lateral force leaves its contact the slip angle that this force needs. Both slips are fractions of the
//   held or ground speed, so a speed-held contact at rest grips with no slip. One solve gives these forces for all
//   gripping contacts together, through the mass and yaw inertia of the body. Wheels that make the same constraint
//   share its force by their grip.
// - Slide: a contact that cannot grip slides. `traction` gives its force from the slip along and across its heading.
//   The other contacts grip with that force as a load. A sliding front axle turns the body less than its steering
//   asks (understeer). A sliding rear axle lets the body turn more (oversteer). A skid-steer side turns the body only
//   when the ends of its ground patch slide sideways (scrub), at rest or at a turn too tight for their slip angle.
// - The yaw rate is a state of the body. The moments of the tire forces about the center of mass change it.
// - base_link moves only the way of the gear, at most at its top speed (see TravelLimits).
// `body` gives the drag and the mass. The wheels give the ground under them.
auto step_wheeled_body(WheeledBodyState& state,
  std::span<const WheelInput> wheels,
  const BodyGeometry& geometry,
  const Terrain& terrain,
  const VehicleBody& body,
  const TractionCurve& traction,
  const TravelLimits& travel,
  double dt) -> WheeledBodyStep;

}// namespace sim
