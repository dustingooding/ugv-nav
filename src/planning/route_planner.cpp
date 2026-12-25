#include "planning/route_planner.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <exception>
#include <span>
#include <string>
#include <utility>

#include "planning/route_shaping.hpp"

namespace planning {

namespace {
  // The course for the vehicle takes seconds to build for a long route. The planner builds it, because the control side
  // cannot wait for it.
  void add_driven_course(RoutePreview& preview, const control::SpeedProfileParams& profile)
  {
    if (preview.course.profile() == profile) { return; }
    preview.driven = preview.course;
    preview.driven->set_speed_profile(profile);
  }
}// namespace

void RoutePlanner::set_map(std::optional<PlannerMap> map)
{
  map_ = std::move(map);
  sensed_.clear();
  readings_.clear();
  sent_around_.reset();
}

void RoutePlanner::change_zones(std::optional<PlannerMap> map)
{
  if (map and map_ and map->area().geometry != map_->area().geometry) { map = map->over(map_->area()); }
  map_ = std::move(map);
  sent_around_.reset();
  if (map_ and not sensed_.empty()) { map_->add_sensed(sensed_); }
  if (map_ and not readings_.empty()) { map_->add_readings(readings_); }
}

auto RoutePlanner::widened_for(const PlanRequest& request) const -> std::optional<PlannerMap>
{
  if (not map_) { return std::nullopt; }
  const costmap::Point vehicle{ .x = request.vehicle.x, .y = request.vehicle.y };
  if (request.drawn.size() < 2) { return widened_for(vehicle); }
  return map_->widened_for(legs_of(control::Path::through_waypoints(request.drawn, request.closure), vehicle));
}

auto RoutePlanner::widened_for(costmap::Point vehicle) const -> std::optional<PlannerMap>
{
  return map_ ? map_->widened_for({ { .from = vehicle, .to = vehicle } }) : std::nullopt;
}

void RoutePlanner::add_sensed(const std::vector<costmap::Point>& lethal_cells)
{
  sensed_.insert(sensed_.end(), lethal_cells.begin(), lethal_cells.end());
  if (map_) { map_->add_sensed(lethal_cells); }
}

auto RoutePlanner::add_readings(const std::vector<costmap::GroundReading>& readings) -> bool
{
  readings_.insert(readings_.end(), readings.begin(), readings.end());
  return map_ and map_->add_readings(readings);
}

auto RoutePlanner::ground_due(costmap::Point vehicle) -> std::shared_ptr<const costmap::GroundSnapshot>
{
  if (not map_) { return nullptr; }
  if (sent_around_ and std::hypot(vehicle.x - sent_around_->x, vehicle.y - sent_around_->y) <= snapshot_spacing) {
    return nullptr;
  }
  sent_around_ = vehicle;
  const double size = map_->local_size() + 2.0 * (snapshot_spacing + snapshot_spare);
  return std::make_shared<const costmap::GroundSnapshot>(map_->ground_around(vehicle, size));
}

auto RoutePlanner::plan(PlanRequest request, const std::function<bool()>& cancelled) const -> PlanResult
{
  PlanResult result{ .request = std::move(request), .preview = std::nullopt, .error = {} };
  if (not map_ and result.request.reason != PlanReason::operator_route) { return result; }
  try {
    // The answer keeps the request as the control side sent it.
    auto judged = result.request;
    judged.profile = on_map_ground(std::move(judged.profile));
    if (result.request.reason == PlanReason::zone_breach) {
      result.preview = way_out(judged, cancelled);
      if (not result.preview) {
        result.error = "found no way out of the zone";
      } else {
        add_driven_course(*result.preview, result.request.profile);
      }
      return result;
    }
    auto proposed = preview(judged, cancelled);
    const bool way_around = proposed.traversable() and not proposed.shaped_legs.empty();
    if (result.request.reason != PlanReason::hold or way_around) {
      add_driven_course(proposed, result.request.profile);
      result.preview = std::move(proposed);
    }
  } catch (const std::exception& failure) {
    result.error = std::string{ "failed: " } + failure.what();
  }
  return result;
}

auto RoutePlanner::judge(VerdictRequest request) const -> RouteVerdict
{
  RouteVerdict verdict{ .request = std::move(request), .impasse = std::nullopt, .error = {} };
  try {
    verdict.impasse = first_impasse_ahead(verdict.request);
    if (not verdict.impasse and not verdict.request.profile.ground) { verdict.error = "the ground is not known"; }
  } catch (const std::exception& failure) {
    verdict.error = std::string{ "failed: " } + failure.what();
  }
  return verdict;
}

auto RoutePlanner::first_impasse_ahead(const VerdictRequest& request) const -> std::optional<control::Impasse>
{
  const control::Course course{ request.waypoints, request.closure, on_map_ground(request.profile) };
  const auto& path = course.path();
  const auto& [evidence, progress, blocked] = request.report;
  const auto ahead = [&](const control::Impasse& item) { return path.normalize_distance(item.distance - progress); };

  auto first = course.impasse_from(
    progress, { .grip = evidence.learned_grip, .resistance = evidence.learned_resistance });
  const auto on_map = map_ ? map_->judge(path, progress).impasse : std::nullopt;
  for (const auto& other : { on_map, blocked }) {
    if (other and (not first or ahead(*other) < ahead(*first))) { first = other; }
  }
  return first;
}

// The planner judges the route on the grip and drag of its ground map, as its costmap does.
auto RoutePlanner::on_map_ground(control::SpeedProfileParams profile) const -> control::SpeedProfileParams
{
  if (map_ and profile.ground) { profile.ground->ground_map = map_->ground_snapshot(); }
  return profile;
}

auto RoutePlanner::way_out(const PlanRequest& request, const std::function<bool()>& cancelled) const
  -> std::optional<RoutePreview>
{
  const control::LearnedGround learned{ .grip = std::nullopt, .resistance = request.learned.resistance };
  const auto& vehicle = request.vehicle;
  const auto waypoints = way_out_of_zones(
    { .x = vehicle.x, .y = vehicle.y, .yaw = vehicle.yaw }, request.profile, learned, *map_, cancelled);
  if (not waypoints) { return std::nullopt; }
  control::Course course{ *waypoints, control::PathClosure::open, request.profile };
  const auto verdict = map_->judge(course.path());
  RouteRequest route{ .waypoints = { waypoints->back() } };
  auto result = preview_route(std::move(route), std::move(course), learned, verdict);
  result.leaves_zone = true;
  if (not result.traversable()) { return std::nullopt; }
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
    const auto before = std::span{ request.drawn }.first(std::min(request.appended_from, request.drawn.size()));
    const auto drawn_before = std::ranges::count_if(
      before, [](const control::Waypoint& waypoint) { return waypoint.kind != control::WaypointKind::searched; });
    const auto first_leg = static_cast<std::size_t>(std::max<std::ptrdiff_t>(0, drawn_before - 1));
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

}// namespace planning
