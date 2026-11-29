#pragma once

#include <optional>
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

  auto operator==(const GroundCapability&) const -> bool = default;
};

struct SpeedProfileParams
{
  double cruise_speed{ 8.0 };
  double max_lateral_acceleration{ 2.5 };
  double max_acceleration{ 1.5 };// comfort cap on net acceleration
  double max_deceleration{ 2.0 };// comfort cap on net deceleration
  std::optional<GroundCapability> ground;// flat ground with unlimited drive when absent

  auto operator==(const SpeedProfileParams&) const -> bool = default;
};

// Net acceleration available at `point` heading along the path at `speed`: the comfort cap, further limited by drive
// against the road load when the ground is known. Negative on slopes the drive cannot climb.
auto available_acceleration(const SpeedProfileParams& params, const PathPoint& point, double speed) -> double;
// Net deceleration available likewise: braking plus the road load. Negative on descents the brakes cannot hold.
auto available_deceleration(const SpeedProfileParams& params, const PathPoint& point, double speed) -> double;

// Speed at each path sample: limited by cruise speed and lateral acceleration, then smoothed by forward
// (acceleration) and backward (braking) passes using the available acceleration and deceleration. Open paths end
// at rest.
auto compute_speed_profile(const Path& path, const SpeedProfileParams& params) -> std::vector<double>;

}// namespace control
