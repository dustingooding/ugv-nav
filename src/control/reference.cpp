#include "control/reference.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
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

namespace {
  // A reference along a route given by its points and planned speeds at each distance along it, starting from the
  // measured speed (when known) and ramping toward the plan at the acceleration available. Where gravity outpulls the
  // brakes it gathers speed at least as fast as gravity forces: a slower reference is one the vehicle could meet only
  // by turning off the path, across the slope, to shed speed.
  auto walk_reference(const std::function<PathPoint(double)>& point_at,
    const std::function<double(double)>& planned_speed,
    const SpeedProfileParams& profile,
    std::optional<double> measured_speed,
    int steps,
    double dt) -> ReferenceTrajectory
  {
    ReferenceTrajectory reference{ .points = {}, .tracking = TrackingMode::position };
    double distance = 0.0;
    double previous_yaw = 0.0;
    std::optional<double> ramp = measured_speed.transform([](double speed) { return std::max(0.0, speed); });
    std::optional<double> slowest = ramp;// the slowest the brakes can bring the vehicle to by here
    auto full_brakes = profile;// what gravity outpulls is the brakes' whole limit, not the share the plan brakes with
    if (full_brakes.ground) { full_brakes.ground->brake_margin = 1.0; }
    for (int k = 0; k <= steps; ++k) {
      const auto point = point_at(distance);
      const double yaw = k == 0 ? point.yaw : unwrap_near(point.yaw, previous_yaw);
      previous_yaw = yaw;
      double speed = planned_speed(distance);
      if (ramp) {
        speed = std::min(speed, *ramp);
        if (available_deceleration(full_brakes, point, *slowest) < 0.0) { speed = std::max(speed, *slowest); }
        ramp = std::max(0.0, speed + available_acceleration(profile, point, speed) * dt);
        slowest = std::max(0.0, speed - available_deceleration(full_brakes, point, speed) * dt);
      }
      reference.points.push_back(
        { .x = point.x, .y = point.y, .yaw = yaw, .speed = speed, .curvature = point.curvature });
      distance += speed * dt;
    }
    return reference;
  }
}// namespace

auto Course::planned_speed_from(double start_distance, const VehicleCondition& condition) const
  -> std::function<double(double)>
{
  const bool replan = condition.learned_grip and profile_.ground;
  auto replanned =
    replan ? speeds_within_grip(start_distance, condition.speed_scale, *condition.learned_grip) : std::vector<double>{};
  return [this, start_distance, scale = condition.speed_scale, replanned = std::move(replanned)](double distance) {
    const double scaled = scale * speed_at(distance);
    if (replanned.empty()) { return scaled; }
    const double ahead = std::max(0.0, distance - start_distance) / path_.spacing();
    const auto index = std::min(static_cast<std::size_t>(ahead), replanned.size() - 2);
    const double t = std::clamp(ahead - static_cast<double>(index), 0.0, 1.0);
    return std::min(scaled, replanned[index] + t * (replanned[index + 1] - replanned[index]));
  };
}

auto Course::reference_from(double start_distance, int steps, double dt, const VehicleCondition& condition) const
  -> ReferenceTrajectory
{
  const auto along_path = [this, start_distance](double travelled) {
    const double distance = start_distance + travelled;
    return path_.is_closed() ? distance : std::min(distance, path_.length());
  };
  const auto planned_speed = planned_speed_from(start_distance, condition);
  return walk_reference([&](double travelled) { return path_.sample(along_path(travelled)); },
    [&](double travelled) { return planned_speed(along_path(travelled)); },
    profile_,
    condition.measured_speed,
    steps,
    dt);
}

auto Course::rejoining_reference(const Pose& pose,
  double start_distance,
  double turning_radius,
  int steps,
  double dt,
  const VehicleCondition& condition) const -> ReferenceTrajectory
{
  const auto nearest = path_.sample(start_distance);
  const double cross_track = std::hypot(pose.x - nearest.x, pose.y - nearest.y);
  double join_distance = start_distance + 2.0 * turning_radius + cross_track;
  if (not path_.is_closed()) { join_distance = std::min(join_distance, path_.length()); }
  const auto join = path_.sample(join_distance);
  const auto rejoin = shortest_dubins_path(pose, { .x = join.x, .y = join.y, .yaw = join.yaw }, turning_radius);

  const auto along_path = [this, join_distance, &rejoin](double travelled) {
    const double distance = join_distance + travelled - rejoin.length();
    return path_.is_closed() ? distance : std::min(distance, path_.length());
  };
  auto params = profile_;
  if (condition.learned_grip and params.ground) { params.ground->grip_ceiling = *condition.learned_grip; }
  const auto planned_speed = planned_speed_from(join_distance, condition);
  return walk_reference(
    [&](double travelled) {
      return travelled < rejoin.length() ? rejoin.sample(travelled) : path_.sample(along_path(travelled));
    },
    [&](double travelled) {
      if (travelled >= rejoin.length()) { return planned_speed(along_path(travelled)); }
      return std::min(planned_speed(join_distance), curvature_limited_speed(rejoin.sample(travelled), params));
    },
    profile_,
    condition.measured_speed,
    steps,
    dt);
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
