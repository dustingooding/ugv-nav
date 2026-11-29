#include "control/speed_profile.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <vector>

namespace control {

namespace {
  auto slope_at(const GroundCapability& ground, const PathPoint& point) -> double
  {
    return ground.terrain.slope_along(point.x, point.y, point.yaw);
  }

  auto body_at(const GroundCapability& ground, const PathPoint& point) -> VehicleBody
  {
    return with_surface(ground.body, ground.surface.at(point.x, point.y));
  }

  // Total tyre/track force per unit mass the ground can take at `point`: μ·g·cos θ.
  auto grip_at(const GroundCapability& ground, const PathPoint& point) -> double
  {
    const auto gradient = ground.terrain.gradient(point.x, point.y);
    const double cos_pitch = 1.0 / std::sqrt(1.0 + gradient.east * gradient.east + gradient.north * gradient.north);
    return body_at(ground, point).traction_coefficient * standard_gravity * cos_pitch;
  }

  // What is left of `total` on the friction circle once `used` of it is spent at right angles.
  auto remaining_grip(double total, double used) -> double { return std::sqrt(std::max(0.0, total * total - used * used)); }

  // Lateral acceleration the plan may use at `point` while holding `speed`: the grip not spent by the drive or
  // brakes holding speed against the road load, scaled by the grip margin.
  auto grip_limited_lateral_acceleration(const GroundCapability& ground, const PathPoint& point, double speed) -> double
  {
    const double hold = road_load(body_at(ground, point), speed, slope_at(ground, point));
    return ground.grip_margin * remaining_grip(grip_at(ground, point), hold);
  }

  // Drive or braking force the ground can take at `point` while cornering at `speed`, out of `fraction` of its grip.
  auto longitudinal_grip(const GroundCapability& ground, const PathPoint& point, double speed, double fraction = 1.0)
    -> double
  {
    return remaining_grip(fraction * grip_at(ground, point), speed * speed * std::abs(point.curvature));
  }

  auto curvature_limited_speed(const PathPoint& point, const SpeedProfileParams& params) -> double
  {
    const double magnitude = std::abs(point.curvature);
    if (magnitude < 1e-9) { return params.cruise_speed; }
    double speed = std::min(params.cruise_speed, std::sqrt(params.max_lateral_acceleration / magnitude));
    if (not params.ground) { return speed; }
    // The road load, and so the grip left for cornering, depends on speed: iterate down to a consistent speed.
    constexpr int refinements = 4;
    for (int i = 0; i < refinements; ++i) {
      speed =
        std::min(speed, std::sqrt(grip_limited_lateral_acceleration(*params.ground, point, speed) / magnitude));
    }
    return speed;
  }

  // Speed after `distance` at constant `acceleration` (which may be negative), never below zero.
  auto reachable_speed(double from_speed, double acceleration, double distance) -> double
  {
    return std::sqrt(std::max(0.0, from_speed * from_speed + 2.0 * acceleration * distance));
  }

  // Backward pass: the fastest speed at `here` from which the vehicle can brake to `next_speed` over `distance`.
  auto brakeable_speed(const SpeedProfileParams& params, const PathPoint& here, double next_speed, double distance)
    -> double
  {
    // The braking available depends on the speed at `here` (cornering and road load): refine from the next speed.
    constexpr int refinements = 3;
    double speed = reachable_speed(next_speed, available_deceleration(params, here, next_speed), distance);
    for (int i = 0; i < refinements; ++i) {
      speed = std::min(speed, reachable_speed(next_speed, available_deceleration(params, here, speed), distance));
    }
    return speed;
  }

  // Forward pass: the fastest speed reachable `distance` beyond `previous` when leaving it at `previous_speed`.
  auto accelerable_speed(const SpeedProfileParams& params, const PathPoint& previous, double previous_speed, double distance)
    -> double
  {
    return reachable_speed(previous_speed, available_acceleration(params, previous, previous_speed), distance);
  }
}// namespace

auto available_acceleration(const SpeedProfileParams& params, const PathPoint& point, double speed) -> double
{
  if (not params.ground) { return params.max_acceleration; }
  const auto& ground = *params.ground;
  const auto body = body_at(ground, point);
  const double slope = slope_at(ground, point);
  const double drive = std::min(
    { drive_limits(body, speed, slope).max_drive, ground.limits.max_acceleration, longitudinal_grip(ground, point, speed) });
  return std::min(params.max_acceleration, drive - road_load(body, speed, slope));
}

auto available_deceleration(const SpeedProfileParams& params, const PathPoint& point, double speed) -> double
{
  if (not params.ground) { return params.max_deceleration; }
  const auto& ground = *params.ground;
  const auto body = body_at(ground, point);
  const double slope = slope_at(ground, point);
  // Braking keeps the grip margin: arriving at a corner faster than planned is what slides a vehicle off it. Drive
  // may use all the grip, as falling behind the plan is safe.
  const double brake = std::min({ drive_limits(body, speed, slope).max_brake,
    ground.limits.max_deceleration,
    longitudinal_grip(ground, point, speed, ground.grip_margin) });
  return std::min(params.max_deceleration, brake + road_load(body, speed, slope));
}

auto compute_speed_profile(const Path& path, const SpeedProfileParams& params) -> std::vector<double>
{
  const auto points = path.points();
  const auto count = points.size();
  std::vector<double> speeds;
  std::ranges::transform(points, std::back_inserter(speeds), [&](const PathPoint& point) {
    return curvature_limited_speed(point, params);
  });

  if (not path.is_closed()) {
    speeds.back() = 0.0;
    for (std::size_t i = count - 1; i-- > 0;) {
      const double ds = points[i + 1].distance - points[i].distance;
      speeds[i] = std::min(speeds[i], brakeable_speed(params, points[i], speeds[i + 1], ds));
    }
    for (std::size_t i = 1; i < count; ++i) {
      const double ds = points[i].distance - points[i - 1].distance;
      speeds[i] = std::min(speeds[i], accelerable_speed(params, points[i - 1], speeds[i - 1], ds));
    }
    return speeds;
  }

  // Closed loops: the final sample duplicates the first, so iterate cyclically over the unique samples and
  // make two laps per pass so limits propagate across the seam.
  const auto unique = count - 1;
  const double ds = path.length() / static_cast<double>(unique);
  for (std::size_t lap_step = 2 * unique; lap_step-- > 0;) {
    const auto i = lap_step % unique;
    speeds[i] = std::min(speeds[i], brakeable_speed(params, points[i], speeds[(i + 1) % unique], ds));
  }
  for (std::size_t lap_step = 1; lap_step <= 2 * unique; ++lap_step) {
    const auto i = lap_step % unique;
    const auto previous = (i + unique - 1) % unique;
    speeds[i] = std::min(speeds[i], accelerable_speed(params, points[previous], speeds[previous], ds));
  }
  speeds.back() = speeds.front();
  return speeds;
}

}// namespace control
