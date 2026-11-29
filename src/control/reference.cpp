#include "control/reference.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <utility>
#include <vector>

#include "control/angles.hpp"

namespace control {

auto make_heading_reference(const VehicleState& state, const HeadingSpeedCommand& command, int steps, double dt)
  -> ReferenceTrajectory
{
  ReferenceTrajectory reference{ .points = {}, .tracking = TrackingMode::heading_speed };
  for (int k = 0; k <= steps; ++k) {
    const double travelled = command.speed * dt * k;
    reference.points.push_back({ .x = state.x + travelled * std::cos(command.heading),
      .y = state.y + travelled * std::sin(command.heading),
      .yaw = command.heading,
      .speed = command.speed,
      .curvature = 0.0 });
  }
  return reference;
}

namespace {
  auto knot_waypoints(const Path& path) -> std::vector<Waypoint>
  {
    std::vector<Waypoint> waypoints;
    std::ranges::transform(path.knots(), std::back_inserter(waypoints), [](const auto& knot) {
      return Waypoint{ .x = knot.x, .y = knot.y };
    });
    return waypoints;
  }

  auto knot_distances(const Path& path) -> std::vector<double>
  {
    std::vector<double> distances;
    std::ranges::transform(path.knots(), std::back_inserter(distances), [](const auto& knot) { return knot.distance; });
    return distances;
  }
}// namespace

Course::Course(const std::vector<Waypoint>& waypoints, PathClosure closure, const SpeedProfileParams& profile)
  : path_{ Path::through_waypoints(waypoints, closure) }, waypoints_{ knot_waypoints(path_) },
    waypoint_distances_{ knot_distances(path_) }, speeds_{ compute_speed_profile(path_, profile) }, profile_{ profile }
{}

void Course::set_speed_profile(const SpeedProfileParams& profile)
{
  profile_ = profile;
  speeds_ = compute_speed_profile(path_, profile);
}

auto Course::speed_at(double distance) const -> double
{
  const double s = path_.normalize_distance(distance);
  const auto index = std::min(static_cast<std::size_t>(s / path_.spacing()), speeds_.size() - 2);
  const double t = std::clamp(s / path_.spacing() - static_cast<double>(index), 0.0, 1.0);
  return speeds_[index] + t * (speeds_[index + 1] - speeds_[index]);
}

auto Course::reference_from(double start_distance,
  int steps,
  double dt,
  std::optional<double> measured_speed,
  double speed_scale) const -> ReferenceTrajectory
{
  ReferenceTrajectory reference{ .points = {}, .tracking = TrackingMode::position };
  double distance = start_distance;
  double previous_yaw = 0.0;
  std::optional<double> ramp = measured_speed.transform([](double speed) { return std::max(0.0, speed); });
  for (int k = 0; k <= steps; ++k) {
    const auto point = path_.sample(distance);
    const double yaw = k == 0 ? point.yaw : unwrap_near(point.yaw, previous_yaw);
    previous_yaw = yaw;
    double speed = speed_scale * speed_at(distance);
    if (ramp) {
      speed = std::min(speed, *ramp);
      ramp = std::max(0.0, speed + available_acceleration(profile_, point, speed) * dt);
    }
    reference.points.push_back(
      { .x = point.x, .y = point.y, .yaw = yaw, .speed = speed, .curvature = point.curvature });

    distance += speed * dt;
    if (not path_.is_closed()) { distance = std::min(distance, path_.length()); }
  }
  return reference;
}

}// namespace control
