#include "app/route_gate.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace app {

auto preview_route(RouteRequest request, control::Course course, const control::LearnedGround& learned) -> RoutePreview
{
  const bool ground_known = course.profile().ground.has_value();
  auto impasse = course.impasse_from(0.0, learned);
  const double length = course.path().length();
  auto time = drive_time(course);
  return { .request = std::move(request),
    .course = std::move(course),
    .ground_known = ground_known,
    .impasse = impasse,
    .length = length,
    .time = time };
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

auto RouteGate::submit(RoutePreview preview) -> std::optional<RouteRequest>
{
  if (auto_approve_) {
    pending_.reset();
    return std::move(preview.request);
  }
  pending_ = std::move(preview);
  return std::nullopt;
}

auto RouteGate::approve() -> std::optional<RouteRequest>
{
  if (not pending_) { return std::nullopt; }
  auto request = std::move(pending_->request);
  pending_.reset();
  return request;
}

auto RouteGate::reject() -> std::optional<RouteRequest>
{
  return approve();
}

}// namespace app
