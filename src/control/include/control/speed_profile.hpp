#pragma once

#include <memory>

#include "costmap/ground_map.hpp"
#include <optional>
#include <span>
#include <vector>

#include "control/axle_grip.hpp"
#include "control/found_ground.hpp"
#include "control/side_grip.hpp"
#include "control/path.hpp"
#include "control/surface.hpp"
#include "control/terrain.hpp"
#include "control/tipping.hpp"
#include "control/vehicle_body.hpp"
#include "control/vehicle_state.hpp"

namespace control {

// Terrain, surface and vehicle capability along the path. With it, the profile plans only:
// - acceleration that the drive can deliver against the grade and road load,
// - braking that the brakes can deliver with them, and
// - cornering within the grip that is left after holding speed.
struct GroundCapability
{
  Terrain terrain;
  VehicleBody body;
  LongitudinalLimits limits;// actuator limits for drive and braking acceleration
  SurfaceField surface{};// grip and rolling-resistance multipliers on `body`
  // When set, the grip and rolling-resistance multipliers come from this ground map (its fused sources, with what the
  // vehicle learned) and not from `surface`. The planner sets it, so that its route verdicts read the ground that its
  // costmap reads. The map must not change while the capability is in use.
  std::shared_ptr<const costmap::GroundMap> ground_map{};
  // What the vehicle found of the ground. Where it knows the grip or the rolling resistance, it counts in the place of
  // the surface above.
  std::optional<FoundGround> found_ground{};
  double grip_margin{ 0.8 };// fraction of the grip left after holding speed and the side slope that cornering uses
  // Fraction of the brake limit that the plan brakes with. The rest lets the controller return to the plan when the
  // vehicle is faster than planned. On a descent that uses most of the brakes, the controller has no other way to slow.
  double brake_margin{ 0.8 };
  // Fraction of the grip that the controller lets its drive and braking use. find_impasse judges climbs and descents
  // with it.
  double drive_grip_margin{ 0.9 };
  // [m/s²] The most grip that the plan uses anywhere, on all surfaces: the grip that the vehicle felt.
  std::optional<double> grip_ceiling{};
  // [m/s²] The rolling resistance beyond that of the map that the vehicle felt, as a deceleration on level ground. It
  // adds to the rolling resistance everywhere.
  double learned_resistance{ 0.0 };
  // The layout of a vehicle on two axles. With it, each axle keeps its tire force within its share of the grip (see
  // axle_shares): its share of the drive or the braking, and of the cornering force and of the force that starts a
  // turn where the curvature changes. Without it, one friction circle holds the tire force of the whole vehicle.
  std::optional<AxleGripLayout> axles{};
  // The layout of a vehicle on two sides. With it, each side keeps its force within its share of the grip (see
  // side_shares): its share of the drive or the braking and of the cornering force, and the difference of side
  // forces that starts a turn where the curvature changes. The scrub of a turn depends on its curvature and not on the
  // speed, so the plan cannot slow for it. The controller keeps the scrub within the grip of the outer side.
  std::optional<SideGripLayout> sides{};
  // Where the center of mass sits over the wheels or sides. With it, find_impasse and the costmap judge where the
  // vehicle tips on a slope, whatever its momentum.
  std::optional<TippingGeometry> tipping{};

  auto operator==(const GroundCapability&) const -> bool = default;
};

struct SpeedProfileParams
{
  double cruise_speed{ 8.0 };
  double max_reverse_speed{ 2.0 };// [m/s] positive: the most that the cruise speed is while the vehicle backs up
  double max_lateral_acceleration{ 2.5 };
  double max_acceleration{ 1.5 };// comfort limit on net acceleration
  double max_deceleration{ 2.0 };// comfort limit on net deceleration
  // [m/s³] The rate at which the controller changes its drive toward braking. Up a climb, the drive that holds speed
  // must change to braking before the vehicle slows. Thus the plan starts braking earlier there. Zero plans an instant
  // change.
  double drive_swing_rate{ 0.0 };
  // [m] The radius of the tightest turn in the path that brings a vehicle back onto its path when it is off the path
  // and faces away from it. Zero disables this path: the vehicle then drives toward the nearest point of the path.
  double turning_radius{ 0.0 };
  // [m] The radius of the tightest turn that the vehicle can make: for an Ackermann vehicle, its wheelbase over the
  // tangent of full lock. Zero: the vehicle can pivot, and no turn is too tight.
  double min_turning_radius{ 0.0 };
  // [m] Where the route turns tighter than min_turning_radius, the vehicle must still pass each waypoint within this
  // distance (see find_impasse).
  double turn_tolerance{ 1.0 };
  std::optional<GroundCapability> ground;// when empty: flat ground with unlimited drive

  auto operator==(const SpeedProfileParams&) const -> bool = default;
};

// The surface under `point`: that of the map, or what the vehicle found there. Ground that the vehicle only learned to be
// worse is never so bad that it alone holds the vehicle at rest there.
auto surface_at(const GroundCapability& ground, const PathPoint& point) -> SurfaceCondition;

// Net acceleration available at `point`, heading along the path at `speed`. The comfort limit applies. On known ground
// the drive against the road load also limits it, and the drive uses at most `grip_fraction` of the grip. It is
// negative on a slope that the drive cannot climb.
auto available_acceleration(const SpeedProfileParams& params, const PathPoint& point, double speed, double grip_fraction = 1.0)
  -> double;
// Net deceleration available at `point`: braking plus the road load. It is negative on a descent that the brakes cannot
// hold.
auto available_deceleration(const SpeedProfileParams& params, const PathPoint& point, double speed) -> double;

// Fastest speed through `point` within the cruise speed, the comfort limit on lateral acceleration and, on known
// ground, the grip that is left for cornering. With the axle layout, the change of curvature also uses grip: it changes
// the yaw rate.
auto curvature_limited_speed(const PathPoint& point, const SpeedProfileParams& params) -> double;
// Lowers each of `speeds` (planned at `points`, `spacing` apart) to the lowest planned speed in the distance that the
// drive needs to swing from holding speed to braking, at params.drive_swing_rate. Thus braking can start where the plan
// needs it.
void allow_for_drive_swing(const SpeedProfileParams& params,
  std::span<const PathPoint> points,
  std::vector<double>& speeds,
  double spacing,
  bool closed);
// Fastest speed at `here` from which the vehicle can brake to `next_speed` over `distance`.
auto brakeable_speed(const SpeedProfileParams& params, const PathPoint& here, double next_speed, double distance)
  -> double;

// lethal_ground: the footprint covers a lethal cell of the traversability map (the planner's map check, not
// find_impasse).
// keep_out, keep_in: the footprint comes too close to a keep-out zone, or to the edge of the keep-in zones from inside.
enum class ImpasseKind { climb, descent, side_slope, turn, lethal_ground, keep_out, keep_in };

struct Impasse
{
  double distance{};// along the path [m]
  double grade{};// rise over run: along the path for a climb or a descent, across it (to the left) for a side slope
  ImpasseKind kind{};
  double curvature{};// [1/m] the tightest curvature of the path before the waypoint, for a turn
  double miss{};// [m] how far from the waypoint the vehicle passes, for a turn
};

// `params` with its ground map as the map for a judgment of passability (see costmap::GroundMap::for_passability): what
// the vehicle learned does not make ground impassable.
auto on_passable_ground(SpeedProfileParams params) -> SpeedProfileParams;

// Returns the first place on `path` where a vehicle stops before the end. The vehicle starts from rest at
// `start_distance` and drives the speed profile on known ground, with the distance along the slope. It stops at:
// - a slope where the vehicle tips over (with a tipping geometry), whatever its momentum: a cliff,
// - a climb that the drive cannot carry it up within the drive grip margin, with the momentum that it has,
// - a descent that the brakes cannot hold within the grip margin, at any entry speed, or
// - a side slope that, with any turn, takes the grip that the drive needs, or
// - a waypoint that the vehicle passes farther than params.turn_tolerance from, because the path turns tighter than
//   params.min_turning_radius. The vehicle drives the path within that radius (Path::within_turning_radius), and the
//   impasse is at that waypoint. This check needs no ground map.
// The check drives a closed path for two laps from its start. It judges on passable ground (see on_passable_ground).
auto find_impasse(const Path& path, const SpeedProfileParams& params, double start_distance = 0.0)
  -> std::optional<Impasse>;

// Speed at each path sample. The cruise speed and the lateral acceleration limit set the first values. A forward pass
// (acceleration) and a backward pass (braking) then smooth them with the available acceleration and deceleration, over
// the distance along the slope. An
// open path ends at `end_speed` [m/s] at most.
auto compute_speed_profile(const Path& path, const SpeedProfileParams& params, double end_speed = 0.0)
  -> std::vector<double>;

}// namespace control
