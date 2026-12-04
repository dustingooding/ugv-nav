#include "control/vehicle_body.hpp"

#include <algorithm>
#include <cmath>

namespace control {

namespace {
  // Rolling resistance increases linearly from zero to its full value over this speed. This keeps the dynamics smooth
  // at rest.
  constexpr double rolling_onset_speed = 0.1;
  // The power-limited drive uses at least this speed. Below it, traction is the limit.
  constexpr double power_floor_speed = 0.5;

  auto pitch(double slope) -> double { return std::atan(slope); }
}// namespace

auto road_load(const VehicleBody& body, double speed, double slope) -> double
{
  const double angle = pitch(slope);
  const double gravity = standard_gravity * std::sin(angle);
  const double rolling = body.rolling_resistance * standard_gravity * std::cos(angle) * std::tanh(speed / rolling_onset_speed);
  const double drag = 0.5 * air_density * body.drag_area * speed * std::abs(speed) / body.mass;
  return gravity + rolling + drag;
}

auto power_limited_drive(const VehicleBody& body, double speed) -> double
{
  return body.max_drive_power / (body.mass * std::max(speed, power_floor_speed));
}

auto drive_limits(const VehicleBody& body, double speed, double slope) -> DriveLimits
{
  const double traction = body.traction_coefficient * standard_gravity * std::cos(pitch(slope));
  return { .max_drive = std::min(traction, power_limited_drive(body, speed)), .max_brake = traction };
}

}// namespace control
