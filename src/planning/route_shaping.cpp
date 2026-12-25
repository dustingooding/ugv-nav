#include "planning/route_shaping.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <iterator>
#include <numbers>
#include <optional>
#include <ranges>

#include "control/ground_costmap.hpp"
#include "costmap/search.hpp"

namespace planning {

namespace {
  auto is_drawn(const control::Waypoint& waypoint) -> bool { return waypoint.kind != control::WaypointKind::searched; }

  // The index of the operator's leg that starts at or before waypoint `index`.
  auto leg_of(const std::vector<control::Waypoint>& waypoints, std::size_t index) -> std::size_t
  {
    const auto end = waypoints.begin() + static_cast<std::ptrdiff_t>(index) + 1;
    const auto drawn = std::count_if(waypoints.begin(), end, is_drawn);
    return static_cast<std::size_t>(std::max<std::ptrdiff_t>(drawn - 1, 0));
  }

  // The index among `waypoints` of the operator's waypoint `leg`. The waypoint count when there is no such waypoint.
  auto index_of_drawn(const std::vector<control::Waypoint>& waypoints, std::size_t leg) -> std::size_t
  {
    std::size_t drawn = 0;
    for (std::size_t index = 0; index < waypoints.size(); ++index) {
      if (not is_drawn(waypoints[index])) { continue; }
      if (drawn == leg) { return index; }
      ++drawn;
    }
    return waypoints.size();
  }

  // The bearing from the operator's waypoint `leg` to the next one (on a closed route, the first after the last).
  auto onward_bearing(const std::vector<control::Waypoint>& waypoints, std::size_t leg) -> double
  {
    const auto drawn_count = static_cast<std::size_t>(std::ranges::count_if(waypoints, is_drawn));
    const auto& from = waypoints[index_of_drawn(waypoints, leg % drawn_count)];
    const auto& to = waypoints[index_of_drawn(waypoints, (leg + 1) % drawn_count)];
    return std::atan2(to.y - from.y, to.x - from.x);
  }

  // The heading nearest `yaw`, within a quarter turn, on which the footprint at `waypoint` stays off lethal ground and
  // the inscribed cells around it, and the vehicle `holds` the pose.
  auto passable_heading(const costmap::Costmap& map,
    const std::function<bool(const costmap::Pose&)>& holds,
    const control::Waypoint& waypoint,
    double yaw) -> std::optional<double>
  {
    constexpr double step = std::numbers::pi / 36.0;// 5°
    constexpr int steps = 18;
    for (int i = 0; i <= steps; ++i) {
      for (const double sign : { 1.0, -1.0 }) {
        const double heading = yaw + sign * i * step;
        const costmap::Pose pose{ .x = waypoint.x, .y = waypoint.y, .yaw = heading };
        if (map.footprint_cost(pose).value < costmap::inscribed and holds(pose)) { return heading; }
      }
    }
    return std::nullopt;
  }

  auto length_of(const std::vector<costmap::Pose>& poses) -> double
  {
    double length = 0.0;
    for (std::size_t i = 1; i < poses.size(); ++i) {
      length += std::hypot(poses[i].x - poses[i - 1].x, poses[i].y - poses[i - 1].y);
    }
    return length;
  }

  // Searched waypoints along `poses`, about `spacing` apart, with none at the ends.
  auto searched_waypoints(const std::vector<costmap::Pose>& poses, double spacing) -> std::vector<control::Waypoint>
  {
    const double total = length_of(poses);
    std::vector<control::Waypoint> waypoints;
    double along = 0.0;
    double since_last = 0.0;
    for (std::size_t i = 1; i < poses.size(); ++i) {
      const double step = std::hypot(poses[i].x - poses[i - 1].x, poses[i].y - poses[i - 1].y);
      along += step;
      since_last += step;
      if (since_last >= spacing and total - along >= 0.5 * spacing) {
        waypoints.push_back({ .x = poses[i].x, .y = poses[i].y, .kind = control::WaypointKind::searched });
        since_last = 0.0;
      }
    }
    return waypoints;
  }
}// namespace

auto shape_route(const std::vector<control::Waypoint>& waypoints,
  control::PathClosure closure,
  const control::SpeedProfileParams& profile,
  const control::LearnedGround& learned,
  const PlannerMap& map,
  const RouteSearchSettings& settings,
  std::size_t first_leg,
  std::optional<double> start_yaw,
  const std::function<bool()>& cancelled) -> ShapedRoute
{
  ShapedRoute route{ .waypoints = waypoints, .legs = {}, .impasse = std::nullopt };
  std::optional<ShapedRoute> as_drawn;
  const auto ground_profile = control::within_learned(profile, learned);
  const auto drawn_count = static_cast<std::size_t>(std::ranges::count_if(waypoints, is_drawn));
  for (std::size_t searches = 0;; ++searches) {
    const control::Course course{ route.waypoints, closure, profile };
    route.waypoints = course.waypoints();
    route.impasse = first_impasse(course.impasse_from(0.0, learned), map.judge(course.path()));
    if (not as_drawn) { as_drawn = route; }
    if (not route.impasse or searches == drawn_count) { break; }

    const auto knots = course.path().knots();
    const auto knot = std::ranges::find_if(knots | std::views::reverse,
      [&](const control::PathKnot& item) { return item.distance <= route.impasse->distance; });
    const auto start_index =
      knot == knots.rend() ? std::size_t{ 0 } : static_cast<std::size_t>(knots.rend() - knot - 1);
    const auto leg = leg_of(route.waypoints, start_index);
    const bool changed = std::ranges::any_of(route.legs, [&](const ShapedLeg& item) { return item.leg == leg; });
    const bool closing_leg = leg + 1 == drawn_count;
    if (leg < first_leg or changed or (closing_leg and not course.path().is_closed())) { break; }

    const auto from = index_of_drawn(route.waypoints, leg);
    const auto to = closing_leg ? route.waypoints.size() : index_of_drawn(route.waypoints, leg + 1);
    const auto goal = closing_leg ? route.waypoints.front() : route.waypoints[to];
    const double from_distance = knots[from].distance;
    const double to_distance = closing_leg ? course.path().length() : knots[to].distance;
    const auto start = route.waypoints[from];
    const double yaw = from == 0 and start_yaw ? *start_yaw : course.path().sample(from_distance).yaw;
    const costmap::Pose start_pose{ .x = start.x, .y = start.y, .yaw = yaw };
    const auto& search_map = map.search_costmap();
    const bool route_end = to + 1 >= route.waypoints.size() and not course.path().is_closed();
    const auto forbids = map.forbidden_from(start_pose);
    const auto search_with = [&](double margin) {
      const auto holds = control::heading_check(ground_profile, margin);
      const costmap::SearchParams search{ .turning_radius = profile.min_turning_radius,
        .cost_penalty = settings.cost_penalty,
        .holds = holds,
        .forbids = forbids,
        .cancelled = cancelled };
      const auto goal_yaw =
        route_end ? std::nullopt : passable_heading(search_map, holds, goal, onward_bearing(route.waypoints, leg + 1));
      return goal_yaw ? costmap::search_path_to_pose(
                          search_map, start_pose, { .x = goal.x, .y = goal.y, .yaw = *goal_yaw }, search)
                      : costmap::search_path(search_map, start_pose, { .x = goal.x, .y = goal.y }, search);
    };
    auto poses = search_with(settings.margin);
    if (not poses and settings.margin > 0.0) { poses = search_with(0.0); }
    if (not poses) { break; }

    auto searched = searched_waypoints(*poses, settings.waypoint_spacing);
    route.waypoints.erase(route.waypoints.begin() + static_cast<std::ptrdiff_t>(from) + 1,
      route.waypoints.begin() + static_cast<std::ptrdiff_t>(to));
    route.waypoints.insert(
      route.waypoints.begin() + static_cast<std::ptrdiff_t>(from) + 1, searched.begin(), searched.end());
    route.legs.push_back(
      { .leg = leg, .from = start, .to = goal, .added_length = length_of(*poses) - (to_distance - from_distance) });
  }
  return route.impasse ? *as_drawn : route;
}

auto way_out_of_zones(const costmap::Pose& start,
  const control::SpeedProfileParams& profile,
  const control::LearnedGround& learned,
  const PlannerMap& map,
  const std::function<bool()>& cancelled) -> std::optional<std::vector<control::Waypoint>>
{
  const auto ground_profile = control::within_learned(profile, learned);
  const auto& settings = map.search();
  const auto search_with = [&](double margin) {
    return costmap::search_path_out(map.search_costmap(),
      start,
      { .turning_radius = profile.min_turning_radius,
        .cost_penalty = settings.cost_penalty,
        .holds = control::heading_check(ground_profile, margin),
        .cancelled = cancelled });
  };
  auto poses = search_with(settings.margin);
  if (not poses and settings.margin > 0.0) { poses = search_with(0.0); }
  if (not poses) { return std::nullopt; }
  auto waypoints = searched_waypoints(*poses, settings.waypoint_spacing);
  waypoints.insert(waypoints.begin(), { .x = start.x, .y = start.y, .kind = control::WaypointKind::searched });
  waypoints.push_back({ .x = poses->back().x, .y = poses->back().y });
  return waypoints;
}

}// namespace planning
