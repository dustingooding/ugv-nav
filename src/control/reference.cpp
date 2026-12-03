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

auto Course::reference_from(double start_distance, int steps, double dt, const VehicleCondition& condition) const
  -> ReferenceTrajectory
{
  const bool replan = condition.learned_grip and profile_.ground;
  const auto replanned =
    replan ? speeds_within_grip(start_distance, condition.speed_scale, *condition.learned_grip) : std::vector<double>{};
  const auto profiled_speed = [&](double distance) {
    const double scaled = condition.speed_scale * speed_at(distance);
    if (not replan) { return scaled; }
    const double ahead = std::max(0.0, distance - start_distance) / path_.spacing();
    const auto index = std::min(static_cast<std::size_t>(ahead), replanned.size() - 2);
    const double t = std::clamp(ahead - static_cast<double>(index), 0.0, 1.0);
    return std::min(scaled, replanned[index] + t * (replanned[index + 1] - replanned[index]));
  };

  ReferenceTrajectory reference{ .points = {}, .tracking = TrackingMode::position };
  double distance = start_distance;
  double previous_yaw = 0.0;
  std::optional<double> ramp = condition.measured_speed.transform([](double speed) { return std::max(0.0, speed); });
  for (int k = 0; k <= steps; ++k) {
    const auto point = path_.sample(distance);
    const double yaw = k == 0 ? point.yaw : unwrap_near(point.yaw, previous_yaw);
    previous_yaw = yaw;
    double speed = profiled_speed(distance);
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

// How far ahead the vehicle could need to stop from cruise: its speed's energy spent against the braking each stretch
// of the path allows, which a descent's gravity takes much of.
auto Course::stopping_distance(const SpeedProfileParams& params, double start_distance) const -> double
{
  constexpr double least_planned_braking = 0.05;// [m/s²] keeps the look-ahead finite where no braking is left
  const double spacing = path_.spacing();
  double energy = 0.5 * params.cruise_speed * params.cruise_speed;
  double distance = 0.0;
  while (energy > 0.0 and distance < path_.length()) {
    const auto point = path_.sample(start_distance + distance);
    const double speed = std::sqrt(2.0 * energy);
    energy -= std::max(least_planned_braking, available_deceleration(params, point, speed)) * spacing;
    distance += spacing;
  }
  return std::min(distance, path_.length());
}

auto Course::speeds_within_grip(double start_distance, double speed_scale, double grip) const -> std::vector<double>
{
  auto params = profile_;
  params.ground->grip_ceiling = grip;
  const double spacing = path_.spacing();
  const auto samples = static_cast<std::size_t>(std::ceil(stopping_distance(params, start_distance) / spacing)) + 2;

  std::vector<PathPoint> points;
  std::vector<double> speeds;
  for (std::size_t i = 0; i < samples; ++i) {
    double distance = start_distance + static_cast<double>(i) * spacing;
    if (not path_.is_closed()) { distance = std::min(distance, path_.length()); }
    points.push_back(path_.sample(distance));
    speeds.push_back(std::min(speed_scale * speed_at(distance), curvature_limited_speed(points.back(), params)));
  }
  for (std::size_t i = samples - 1; i-- > 0;) {
    speeds[i] = std::min(speeds[i], brakeable_speed(params, points[i], speeds[i + 1], spacing));
  }
  allow_for_drive_swing(params, points, speeds, spacing, false);
  return speeds;
}

}// namespace control
