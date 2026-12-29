#include "planning/route_gate.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace planning {

auto preview_route(RouteRequest request,
  control::Course course,
  const control::LearnedGround& learned,
  const std::optional<MapVerdict>& map) -> RoutePreview
{
  course.set_most_offset(request.most_offset);
  const bool ground_known = course.profile().ground.has_value();
  auto impasse = first_impasse(course.impasse_from(0.0, learned), map);
  const double length = course.path().length();
  auto time = drive_time(course);
  return { .request = std::move(request),
    .course = std::move(course),
    .ground_known = ground_known,
    .impasse = impasse,
    .cost = map.transform([](const MapVerdict& verdict) { return verdict.cost; }),
    .length = length,
    .time = time,
    .shaped_legs = {},
    .appended_from = 0 };
}

auto replacement_waypoints(std::vector<control::Waypoint> waypoints,
  control::PathClosure closure,
  const control::VehicleState& vehicle) -> std::vector<control::Waypoint>
{
  constexpr double start_gap = 1.0;// [m]
  if (not control::is_closed(closure) and not waypoints.empty()
      and std::hypot(waypoints.front().x - vehicle.x, waypoints.front().y - vehicle.y) > start_gap) {
    waypoints.insert(waypoints.begin(), control::Waypoint{ .x = vehicle.x, .y = vehicle.y });
  }
  return waypoints;
}

auto drive_time(const control::Course& course) -> std::optional<double>
{
  constexpr double least_speed = 1e-6;// [m/s]
  const auto points = course.path().points();
  const auto& speeds = course.speeds();
  const auto& profile = course.profile();
  double speed = 0.0;
  double time = 0.0;
  for (std::size_t i = 0; i + 1 < points.size(); ++i) {
    const double ds = points[i + 1].distance - points[i].distance;
    const double acceleration = control::available_acceleration(profile, points[i], speed);
    const double next = std::min(speeds[i + 1], std::sqrt(std::max(0.0, speed * speed + 2.0 * acceleration * ds)));
    const double mean = 0.5 * (speed + next);
    if (mean <= least_speed) { return std::nullopt; }
    time += ds / mean;
    speed = next;
  }
  return time;
}

auto RouteGate::submit(RoutePreview preview) -> std::optional<RoutePreview>
{
  if (auto_approve_) {
    pending_.reset();
    return preview;
  }
  pending_ = std::move(preview);
  return std::nullopt;
}

auto RouteGate::approve() -> std::optional<RoutePreview>
{
  auto preview = std::move(pending_);
  pending_.reset();
  return preview;
}

auto RouteGate::reject() -> std::optional<RouteRequest>
{
  return approve().transform([](RoutePreview preview) { return std::move(preview.request); });
}

}// namespace planning
