#pragma once

#include <optional>
#include <span>
#include <vector>

#include "control/path.hpp"
#include "control/surface.hpp"
#include "control/terrain.hpp"
#include "control/vehicle_body.hpp"
#include "control/vehicle_state.hpp"

namespace control {

// Terrain, surface and vehicle capability along the path. With it, the profile only plans acceleration the drive can
// deliver against the grade and road load, braking the brakes can deliver with it, and cornering within the grip left
// over from holding speed.
struct GroundCapability
{
  Terrain terrain;
  VehicleBody body;
  LongitudinalLimits limits;// actuator limits on drive and braking acceleration
  SurfaceField surface{};// grip and rolling-resistance multipliers on `body`
  double grip_margin{ 0.8 };// fraction of the grip left over from holding speed that the plan may use for cornering
  // Fraction of the brakes' limit the plan may brake with, leaving the rest for the controller to catch up with the
  // plan when it arrives faster: down a descent that takes most of the brakes, it has nothing else to slow with.
  double brake_margin{ 0.8 };
  // Fraction of the grip the controller lets its drive and braking use: what find_impasse judges climbs and descents by.
  double drive_grip_margin{ 0.9 };
  // Most grip [m/s²] the plan may count on anywhere, whatever the surface: what the vehicle has felt it to be.
  std::optional<double> grip_ceiling{};

  auto operator==(const GroundCapability&) const -> bool = default;
};

struct SpeedProfileParams
{
  double cruise_speed{ 8.0 };
  double max_lateral_acceleration{ 2.5 };
  double max_acceleration{ 1.5 };// comfort cap on net acceleration
  double max_deceleration{ 2.0 };// comfort cap on net deceleration
  // How fast the controller swings its drive toward braking [m/s³]. Holding speed up a climb takes drive that must
  // swing to braking before the vehicle slows, so braking is planned that much earlier there. Zero plans an instant
  // swing.
  double drive_swing_rate{ 0.0 };
  // The tightest turn [m] planned to bring a vehicle that is off its path and facing away from it back onto it. Zero
  // plans none: the vehicle heads for the nearest point of the path, which it may never reach.
  double turning_radius{ 0.0 };
  std::optional<GroundCapability> ground;// flat ground with unlimited drive when absent

  auto operator==(const SpeedProfileParams&) const -> bool = default;
};

// Net acceleration available at `point` heading along the path at `speed`: the comfort cap, further limited by drive
// against the road load when the ground is known, the drive using at most `grip_fraction` of the grip. Negative on
// slopes the drive cannot climb.
auto available_acceleration(const SpeedProfileParams& params, const PathPoint& point, double speed, double grip_fraction = 1.0)
  -> double;
// Net deceleration available likewise: braking plus the road load. Negative on descents the brakes cannot hold.
auto available_deceleration(const SpeedProfileParams& params, const PathPoint& point, double speed) -> double;

// Fastest speed through `point` within the cruise speed, the comfort cap on lateral acceleration and, on known
// ground, the grip left for cornering.
auto curvature_limited_speed(const PathPoint& point, const SpeedProfileParams& params) -> double;
// Lowers each of `speeds` (planned at `points`, `spacing` apart) to the slowest the plan asks for while the drive
// holding speed there swings to braking at params.drive_swing_rate, so braking can start where the plan needs it.
void allow_for_drive_swing(const SpeedProfileParams& params,
  std::span<const PathPoint> points,
  std::vector<double>& speeds,
  double spacing,
  bool closed);
// Fastest speed at `here` from which the vehicle can brake to `next_speed` over `distance`.
auto brakeable_speed(const SpeedProfileParams& params, const PathPoint& here, double next_speed, double distance)
  -> double;

enum class ImpasseKind { climb, descent };

struct Impasse
{
  double distance{};// along the path [m]
  double grade{};// rise over run along the path
  ImpasseKind kind{};
};

// The first place on `path` where a vehicle setting off from rest at its start and driving the speed profile comes to
// rest short of the end, on known ground: a climb its drive cannot carry it up within the drive grip margin, even with the
// momentum it has gathered, or a descent its brakes cannot hold within it, however slowly it is entered. Closed paths
// are driven for two laps.
auto find_impasse(const Path& path, const SpeedProfileParams& params) -> std::optional<Impasse>;

// Speed at each path sample: limited by cruise speed and lateral acceleration, then smoothed by forward
// (acceleration) and backward (braking) passes using the available acceleration and deceleration. Open paths end
// at rest.
auto compute_speed_profile(const Path& path, const SpeedProfileParams& params) -> std::vector<double>;

}// namespace control
