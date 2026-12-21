#pragma once

#include <cstddef>
#include <optional>
#include <vector>

#include "app/app_settings.hpp"
#include "app/planner_map.hpp"
#include "control/path.hpp"
#include "control/reference.hpp"

namespace app {

// A leg of the operator's route that route search changed: `leg` is the index of its first waypoint among the
// operator's waypoints, `from` and `to` are its waypoints, and the searched leg is `added_length` longer than the leg
// as drawn.
struct ShapedLeg
{
  std::size_t leg{};
  control::Waypoint from;
  control::Waypoint to;
  double added_length{};// [m]
};

// A route after search: the operator's waypoints in order, with searched waypoints on the legs that search changed,
// and the first impasse that remains on it.
struct ShapedRoute
{
  std::vector<control::Waypoint> waypoints;
  std::vector<ShapedLeg> legs;
  std::optional<control::Impasse> impasse;
};

// Searches around the impasses of a route on the planner's map, one leg at a time. The planner judges the route as it
// judges a preview: the first of the impasse on the course (within the learned ground) and the lethal ground.
// - The leg of the first impasse is searched from its first waypoint, at the heading of the path there, with the
//   vehicle's turning radius and footprint. The first leg starts at `start_yaw` when it is set: the heading of a
//   vehicle at the first waypoint.
// - The search ends at the leg's last waypoint on the heading of the next leg, or on the passable heading nearest it.
//   At the end of an open route, the vehicle arrives on any heading.
// - The vehicle holds each searched pose on its heading with `settings.margin` to spare (see control::heading_check),
//   or with none when no path has that margin.
// - The searched leg gets searched waypoints about waypoint_spacing apart.
// Search changes each leg at most once, and only from `first_leg`. It stops when the route is traversable, when search
// finds no path, or when an impasse stays on a changed leg. A route that search does not make traversable stays as
// drawn, with its own first impasse. When `cancelled` becomes true, search stops soon and finds no path.
auto shape_route(const std::vector<control::Waypoint>& waypoints,
  control::PathClosure closure,
  const control::SpeedProfileParams& profile,
  const control::LearnedGround& learned,
  const PlannerMap& map,
  const RouteSearchSettings& settings,
  std::size_t first_leg = 0,
  std::optional<double> start_yaw = std::nullopt,
  const std::function<bool()>& cancelled = {}) -> ShapedRoute;

// The waypoints of the cheapest way for a vehicle in a zone to ground that is clear of all zones by the zone margin. The
// last one is on that ground, and the vehicle can stop there. Empty when the vehicle cannot get there.
auto way_out_of_zones(const costmap::Pose& start,
  const control::SpeedProfileParams& profile,
  const control::LearnedGround& learned,
  const PlannerMap& map,
  const std::function<bool()>& cancelled = {}) -> std::optional<std::vector<control::Waypoint>>;

}// namespace app
