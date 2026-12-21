#include "app/route_planner.hpp"

#include <algorithm>
#include <cmath>
#include <exception>
#include <utility>

#include "app/route_shaping.hpp"

namespace app {

void RoutePlanner::add_sensed(const std::vector<costmap::Point>& lethal_cells)
{
  if (map_) { map_->add_sensed(lethal_cells); }
}

auto RoutePlanner::plan(PlanRequest request, const std::function<bool()>& cancelled) const -> PlanResult
{
  PlanResult result{ .request = std::move(request), .preview = std::nullopt, .error = {} };
  if (not map_ and result.request.reason != PlanReason::operator_route) { return result; }
  try {
    auto proposed = preview(result.request, cancelled);
    const bool way_around = proposed.traversable() and not proposed.shaped_legs.empty();
    if (result.request.reason != PlanReason::hold or way_around) { result.preview = std::move(proposed); }
  } catch (const std::exception& failure) {
    result.error = failure.what();
  }
  return result;
}

auto RoutePlanner::preview(const PlanRequest& request, const std::function<bool()>& cancelled) const -> RoutePreview
{
  // The planner judges what the vehicle can pass on the grip of its map, as its costmap does. The learned grip starts
  // cautious. It sets the speed of the vehicle, not the ground that the planner calls passable. The learned resistance
  // is a measurement, so it counts here.
  const control::LearnedGround learned{ .grip = std::nullopt, .resistance = request.learned.resistance };
  const auto& vehicle = request.vehicle;
  auto waypoints = request.drawn;
  // The rest of a closed route goes through the vehicle's position, so that search of the leg that the vehicle is on
  // starts there.
  const bool joins_loop = request.reason != PlanReason::operator_route and control::is_closed(request.closure);
  if (joins_loop) {
    waypoints.insert(waypoints.begin(), { .x = vehicle.x, .y = vehicle.y, .kind = control::WaypointKind::suggested });
  }
  std::vector<ShapedLeg> shaped_legs;
  if (map_) {
    // Search of an append starts at the leg that joins it.
    const auto first_leg = request.appended_from > 0 ? request.appended_from - 1 : 0;
    // A replacement from the vehicle starts on the vehicle's heading.
    const bool from_vehicle = request.route.mode == RouteMode::replace
                              and std::hypot(waypoints.front().x - vehicle.x, waypoints.front().y - vehicle.y) < 1e-6;
    const auto start_yaw = from_vehicle ? std::optional<double>{ vehicle.yaw } : std::nullopt;
    auto shaped = shape_route(
      waypoints, request.closure, request.profile, learned, *map_, map_->search(), first_leg, start_yaw, cancelled);
    waypoints = std::move(shaped.waypoints);
    shaped_legs = std::move(shaped.legs);
  }
  // The place where a way around starts is not a waypoint of the operator, so it is not scored. The next replan leaves
  // it out.
  const bool starts_at_place =
    request.reason != PlanReason::operator_route and request.drawn.size() > request.route.waypoints.size();
  if (joins_loop or starts_at_place) { waypoints.front().kind = control::WaypointKind::searched; }
  control::Course course{ waypoints, request.closure, request.profile };
  auto verdict = map_.transform([&](const PlannerMap& map) { return map.judge(course.path()); });
  auto result = preview_route(request.route, std::move(course), learned, verdict);
  result.shaped_legs = std::move(shaped_legs);
  result.appended_from = request.appended_from;
  return result;
}

}// namespace app
