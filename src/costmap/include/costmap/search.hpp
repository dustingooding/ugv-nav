#pragma once

#include <optional>
#include <vector>

#include "costmap/costmap.hpp"

namespace costmap {

struct SearchParams
{
  double turning_radius{};// [m] the tightest turn of base_link; 0 for a vehicle that pivots in place
  double cost_penalty{ 2.0 };// a step over ground of max_graded cost counts (1 + cost_penalty) times its length
};

// The cheapest path of base_link from `start` to `goal` on the map that keeps the footprint off lethal ground and off
// the inscribed cells around it, as a hybrid A*. A path that starts on inscribed cells may leave them, but not come
// back. The vehicle drives forward in straight steps and arcs at the turning
// radius, or turns in place when that radius is 0. Each step costs its length, more over expensive ground (see
// cost_penalty). The poses run from the start to the goal, at most about a cell apart. Empty when no such path stays
// on the map.
// - search_path: the vehicle arrives at the goal point on any heading.
// - search_path_to_pose: the vehicle arrives at the goal on the goal's heading.
auto search_path(const Costmap& map, const Pose& start, Point goal, const SearchParams& params)
  -> std::optional<std::vector<Pose>>;
auto search_path_to_pose(const Costmap& map, const Pose& start, const Pose& goal, const SearchParams& params)
  -> std::optional<std::vector<Pose>>;

}// namespace costmap
