#pragma once

#include <cstddef>
#include <functional>
#include <optional>
#include <vector>

#include "costmap/costmap.hpp"

namespace costmap {

struct SearchParams
{
  double turning_radius{};// [m] the tightest turn of base_link; 0 for a vehicle that pivots in place
  double cost_penalty{ 2.0 };// a step over ground of max_graded cost counts (1 + cost_penalty) times its length
  // Whether the vehicle holds a pose on its heading, for ground that it passes on some headings only. The search keeps
  // off the other poses as it keeps off inscribed cells. Empty: it holds each pose that the costs allow.
  std::function<bool(const Pose&)> holds{};
  // Whether a rule forbids a pose. The search keeps off it as it keeps off lethal ground. Empty: no pose is forbidden.
  std::function<bool(const Pose&)> forbids{};
  // The poses that the search expands before it checks, once, whether there can be a way: whether any pose leads into
  // the goal at the turning radius, and whether the cells leave a way to it. The check costs more than an easy search,
  // and it ends a search that would find nothing.
  std::size_t proof_after{ 50'000 };
  // The goal is open when more poses than this lead into it. The check then ends, and the search goes on.
  std::size_t open_goal_poses{ 5'000 };
  // Whether the caller no longer wants the path. The search asks now and then, and then ends with no path. Empty: it
  // runs to its end.
  std::function<bool()> cancelled{};
};

// The cheapest path of base_link from `start` to `goal` on the map that keeps the footprint off lethal ground and off
// the inscribed cells around it, and holds each pose (see SearchParams::holds), as a hybrid A*. A path that starts on
// inscribed cells or on a pose that does not hold may leave them, but not come back. The vehicle drives forward in
// straight steps and arcs at the turning radius, or turns in place when that radius is 0. Each step costs its length,
// more over expensive ground (see cost_penalty). The poses run from the start to the goal, at most about a cell apart.
// Empty when no such path stays on the map.
// - search_path: the vehicle arrives at the goal point on any heading.
// - search_path_to_pose: the vehicle arrives at the goal on the goal's heading.
auto search_path(const Costmap& map, const Pose& start, Point goal, const SearchParams& params)
  -> std::optional<std::vector<Pose>>;
auto search_path_to_pose(const Costmap& map, const Pose& start, const Pose& goal, const SearchParams& params)
  -> std::optional<std::vector<Pose>>;

// The cheapest path of base_link from `start`, on inscribed cells or on a pose that does not hold, to the first pose
// off them. It drives as search_path does. Empty when the vehicle cannot get off them.
auto search_path_out(const Costmap& map, const Pose& start, const SearchParams& params)
  -> std::optional<std::vector<Pose>>;

}// namespace costmap
