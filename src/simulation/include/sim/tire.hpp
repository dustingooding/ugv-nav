#pragma once

#include <optional>

#include "sim/travel_limits.hpp"

namespace sim {

// Force-slip curve of a tire or side (a brush model):
// - A force needs slip. At a light force the stiffness sets the slip, the same on all ground.
// - Near the grip the curve bends. The force peaks at a slip of 3μ/stiffness, so the peak comes sooner on slick ground.
// - Past the peak the force falls toward the sliding grip as the slip increases.
// - Slips combine as fractions of their peak slips. The model keeps no slip angle: the body follows its heading
//   while it grips.
struct TractionCurve
{
  // Force per unit normal load, per unit slip ratio. Slip ratio = (wheel speed − ground speed) / speed.
  double longitudinal_stiffness{ 27.0 };
  double cornering_stiffness{ 27.0 };// force per unit normal load, per radian of slip angle
  double sliding_fraction{ 0.75 };// fraction of the peak grip during a full slide
  // Rotating mass of torque-driven wheels and drivetrain, as a fraction of the vehicle mass. It sets how fast a drive
  // or brake force that is larger than the grip spins the wheels or locks them.
  double wheel_inertia_ratio{ 0.1 };
};

// A tire force per unit mass of the vehicle: along the wheel heading and across it (positive left).
struct TireForce
{
  double drive{};
  double lateral{};
};

// Slip ratio and slip angle at which the tire grips hardest on ground with friction coefficient `mu`.
struct PeakSlip
{
  double ratio{};
  double angle{};
};

auto peak_slip(const TractionCurve& traction, double mu) -> PeakSlip;

// The fraction of the grip that a sliding tire passes at `slip` (a fraction of the peak slip). A slide starts only when
// the demand is more than the grip. Thus the force stays at the peak until the slip passes the peak slip (below that,
// the brush curve of a gripping tire applies). Then it falls toward the sliding grip.
auto sliding_fraction_at(double slip, const TractionCurve& traction) -> double;

// The speed that slip is measured against: the faster of the ground and the wheel, and at least 1 m/s, so slip ratios
// and angles stay finite at rest.
auto slip_reference(double ground_speed, double wheel_speed) -> double;

// The sliding force of spinning or locked wheels, or of sides, from the slip along and across the heading. With no
// slip, the force points in the direction of `wanted`.
auto sliding_force(double ground_speed,
  double wheel_speed,
  double lateral_speed,
  const TireForce& wanted,
  double grip,
  const PeakSlip& peak,
  const TractionCurve& traction) -> TireForce;

// A tire that slides sideways on a wheel that still rolls passes the drive that it is asked for, at the slip along the
// heading that balances the wheel. The rest of the sliding force acts across.
struct RollingSlide
{
  TireForce force;
  double slip_velocity{};// wheel minus ground speed
};

// Returns nothing when the drive is more than the sliding tire can pass: the wheels spin or lock.
auto rolling_slide(double lateral_speed,
  double reference,
  const TireForce& wanted,
  double grip,
  const PeakSlip& peak,
  const TractionCurve& traction) -> std::optional<RollingSlide>;

// Friction stops a slip. Within one step it cannot reverse the slip.
auto at_most(double force, double wanted) -> double;

// The surface speed of torque-driven wheels, and whether they spin or lock.
struct WheelState
{
  double speed{};
  bool slipping{};
};

// What one step did to the tire of a torque-driven wheel.
struct WheelStep
{
  double ground_speed{};// along the wheel heading, after the step
  double previous_slip{};// wheel minus ground speed, before the step
  bool grips{};
  std::optional<double> rolling_slip{};// the slip of a rolling slide
  TireForce passed{};
  double unpassed_drive{};// the torque, as a force per unit mass, that the tire did not pass
  double grip{};
  PeakSlip peak{};
  double inertia_ratio{};// rotating mass of the wheels, as a fraction of the vehicle mass
  TravelLimits travel{};// of the vehicle
};

// Torque-driven wheels:
// - While they grip, they turn faster or slower than the ground by the slip that their force needs.
// - In a sideways slide, they roll at the slip that balances them.
// - Torque that the tire cannot pass spins them past the peak slip, or slows them to a lock. They roll again when the
//   drag of the tire brings them back below it.
// The motor does not spin a wheel past the top speed of the vehicle. The ground can roll it faster: a steered wheel is on
// a wider circle than base_link.
void update_wheel_speed(WheelState& wheel, const WheelStep& step, double dt);

}// namespace sim
