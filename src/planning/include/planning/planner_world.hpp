#pragma once

#include <map>
#include <string>
#include <vector>

#include "control/ground_costmap.hpp"
#include "control/speed_profile.hpp"
#include "costmap/costmap.hpp"
#include "costmap/footprint.hpp"
#include "costmap/ground_map.hpp"
#include "costmap/learned_ground.hpp"
#include "costmap/zones.hpp"
#include "planning/map_area.hpp"

namespace planning {

// Route search on the planner's map (see shape_route).
struct RouteSearchSettings
{
  double cost_penalty{ 2.0 };// a step over ground of the highest graded cost counts (1 + cost_penalty) times its length
  double waypoint_spacing{ 1.0 };// [m] between the waypoints that search puts on a leg
  // The share of its grip, drive and brakes that the vehicle keeps free on each searched pose (see
  // control::heading_check), 0 to 1. When no path has this margin, search tries again with none.
  double margin{ 0.4 };

  auto operator==(const RouteSearchSettings&) const -> bool = default;
};

// The planner's traversability map: the first area that it covers, its cells and its costs.
struct PlannerMapSettings
{
  double min_x{ -50.0 };// [m]
  double min_y{ -50.0 };
  double max_x{ 160.0 };
  double max_y{ 100.0 };
  double resolution{ 0.5 };// [m] the side of a cell
  MapAreaParams growth{};// how the map grows past this area, to cover a route and the vehicle
  // [m] The planner keeps the vehicle outline this far from the edge of each zone. The guidance uses the edge itself.
  double zone_margin{ 1.0 };
  costmap::CostmapParams params{};
  control::GroundCostParams ground{};
  RouteSearchSettings search{};
};

// All that the planner builds its map from: the ground and the zones of the site, and the vehicle that drives there.
struct PlannerWorld
{
  // What is known of the ground, by the name of each source: for example the terrain and the surface. The planner's map
  // fuses them. Empty: nothing is known, so the planner judges routes on the zones alone.
  std::map<std::string, costmap::GroundSource> ground;
  // The limits of the vehicle. Without a ground capability, the map has no ground cost.
  control::SpeedProfileParams vehicle;
  costmap::Footprint footprint;
  std::vector<costmap::Zone> zones;
  PlannerMapSettings map{};
  // What the vehicle learned of the ground on its earlier drives. It is learned ground on the planner's map too. Empty:
  // nothing.
  costmap::GroundSource earlier_drives{};
  double local_size{ 60.0 };// [m] the side of the vehicle's local map, which the planner gives its ground
  costmap::LearnedGroundParams learned{};// how the readings of the vehicle go onto the map
};

}// namespace planning
