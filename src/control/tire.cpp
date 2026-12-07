#include "control/tire.hpp"

#include <algorithm>
#include <cmath>

namespace control {

namespace {
  // Below this speed, slip is measured against this speed, so slip ratios and angles stay finite at rest.
  constexpr double slip_reference_speed = 1.0;

  // The fraction of the grip that a sliding tire passes at `slip` (a fraction of the peak slip). A slide starts only
  // when the demand is more than the grip. Thus the force stays at the peak until the slip passes the peak slip (below
  // that, the brush curve of a gripping tire applies). Then it falls toward the sliding grip.
  auto sliding_fraction_at(double slip, const TractionCurve& traction) -> double
  {
    if (slip <= 1.0) { return 1.0; }
    return traction.sliding_fraction + (1.0 - traction.sliding_fraction) / slip;
  }
}// namespace

auto slip_reference(double ground_speed, double wheel_speed) -> double
{
  return std::max({ std::abs(ground_speed), std::abs(wheel_speed), slip_reference_speed });
}

auto peak_slip(const TractionCurve& traction, double mu) -> PeakSlip
{
  return { .ratio = 3.0 * mu / traction.longitudinal_stiffness, .angle = 3.0 * mu / traction.cornering_stiffness };
}

namespace {
  // The slip velocity along the heading (wheel speed − ground speed) that a gripping tire needs to pass `force`. This
  // is the inverse of the brush curve, applied along the force direction.
  auto gripping_slip(const TireForce& force, double grip, const PeakSlip& peak, double reference) -> double
  {
    const double magnitude = std::hypot(force.drive, force.lateral);
    if (magnitude < 1e-12 or grip <= 0.0) { return 0.0; }
    const double used = std::min(1.0, magnitude / grip);
    const double slip = 1.0 - std::cbrt(1.0 - used);
    return slip * (force.drive / magnitude) * peak.ratio * reference;
  }
}// namespace

// The sliding force of spinning or locked wheels, or of tracks:
// - Each slip (along and across the heading) is divided by its peak slip. Together they set the force direction.
// - How far the slip is past the peak sets the fraction of the grip that the tire passes.
// - With no slip, the force points in the direction that stops the slide.
auto sliding_force(double ground_speed,
  double wheel_speed,
  double lateral_speed,
  const TireForce& wanted,
  double grip,
  const PeakSlip& peak,
  const TractionCurve& traction) -> TireForce
{
  const double reference = slip_reference(ground_speed, wheel_speed);
  const double along = (wheel_speed - ground_speed) / (reference * peak.ratio);
  const double across = -lateral_speed / (reference * std::tan(peak.angle));
  const double slip = std::hypot(along, across);
  if (slip < 1e-9) {
    const double wanted_magnitude = std::max(std::hypot(wanted.drive, wanted.lateral), 1e-12);
    return { .drive = grip * wanted.drive / wanted_magnitude, .lateral = grip * wanted.lateral / wanted_magnitude };
  }
  const double strength = sliding_fraction_at(slip, traction);
  return { .drive = strength * grip * along / slip, .lateral = strength * grip * across / slip };
}

auto rolling_slide(double lateral_speed,
  double reference,
  const TireForce& wanted,
  double grip,
  const PeakSlip& peak,
  const TractionCurve& traction) -> std::optional<RollingSlide>
{
  const double request = wanted.drive;
  const double across = -lateral_speed / (reference * std::tan(peak.angle));
  if (std::abs(across) < 1e-9) {
    // No sideways slip points the force yet. The drive gets the force it asks for. The rest acts toward the wanted
    // slide.
    if (std::abs(request) >= grip) { return std::nullopt; }
    const double lateral = std::copysign(std::sqrt(grip * grip - request * request), wanted.lateral);
    return RollingSlide{ .force = { .drive = request, .lateral = lateral }, .slip_velocity = 0.0 };
  }
  // The force along the heading at the slip `along` (a fraction of the peak slip), with the given slip across.
  const auto along_force = [&](double along) {
    const double slip = std::hypot(along, across);
    return sliding_fraction_at(slip, traction) * grip * along / slip;
  };
  // The force along the heading rises with the slip to a maximum, then falls toward the sliding grip. Find the
  // maximum.
  constexpr int samples = 200;
  constexpr double widest = 1e3;
  double strongest_slip = 0.0;
  double strongest = 0.0;
  for (int i = 0; i <= samples; ++i) {
    const double along = 1e-3 * std::pow(widest / 1e-3, static_cast<double>(i) / samples);
    if (const double force = along_force(along); force > strongest) {
      strongest = force;
      strongest_slip = along;
    }
  }
  if (std::abs(request) > strongest) { return std::nullopt; }
  double low = 0.0;
  double high = strongest_slip;
  constexpr int bisections = 60;
  for (int i = 0; i < bisections; ++i) {
    const double middle = 0.5 * (low + high);
    (along_force(middle) < std::abs(request) ? low : high) = middle;
  }
  const double along = std::copysign(0.5 * (low + high), request);
  const double slip = std::hypot(along, across);
  return RollingSlide{ .force = { .drive = request, .lateral = sliding_fraction_at(slip, traction) * grip * across / slip },
    .slip_velocity = along * peak.ratio * reference };
}

auto at_most(double force, double wanted) -> double { return std::clamp(force, std::min(0.0, wanted), std::max(0.0, wanted)); }

void update_wheel_speed(WheelState& wheel, const WheelStep& step, double dt)
{
  const double ground_speed = step.ground_speed;
  const auto grip_again = [&] {
    const double reference = slip_reference(ground_speed, ground_speed);
    wheel.speed =
      std::clamp(ground_speed + gripping_slip(step.passed, step.grip, step.peak, reference), 0.0, step.max_speed);
    wheel.slipping = false;
  };
  if (step.grips) {
    grip_again();
    return;
  }
  if (step.rolling_slip) {
    wheel.speed = std::clamp(ground_speed + *step.rolling_slip, 0.0, step.max_speed);
    wheel.slipping = false;
    return;
  }
  const double spun_slip = step.previous_slip + step.unpassed_drive / step.inertia_ratio * dt;
  wheel.speed = std::clamp(ground_speed + spun_slip, 0.0, step.max_speed);
  const double slip = wheel.speed - ground_speed;
  // A slide ends when the drag of the tire brings the slip back through zero.
  const bool reversed = wheel.slipping and step.previous_slip * slip < 0.0;
  const bool past_peak = std::abs(slip) > step.peak.ratio * slip_reference(ground_speed, wheel.speed);
  const bool spinning_further = std::abs(slip) > std::abs(step.previous_slip);
  wheel.slipping = not reversed and (past_peak or spinning_further);
  if (not wheel.slipping) { grip_again(); }
}

}// namespace control
