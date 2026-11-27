#include "control/speed_profile.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <vector>

namespace control {

namespace {
  auto curvature_limited_speed(double curvature, const SpeedProfileParams& params) -> double
  {
    const double magnitude = std::abs(curvature);
    if (magnitude < 1e-9) { return params.cruise_speed; }
    return std::min(params.cruise_speed, std::sqrt(params.max_lateral_acceleration / magnitude));
  }

  // Speed after `distance` at constant `acceleration` (which may be negative), never below zero.
  auto reachable_speed(double from_speed, double acceleration, double distance) -> double
  {
    return std::sqrt(std::max(0.0, from_speed * from_speed + 2.0 * acceleration * distance));
  }

  auto slope_at(const GroundCapability& ground, const PathPoint& point) -> double
  {
    return ground.terrain.slope_along(point.x, point.y, point.yaw);
  }

  // Backward pass: the fastest speed at `here` from which the vehicle can brake to `next_speed` over `distance`.
  auto brakeable_speed(const SpeedProfileParams& params, const PathPoint& here, double next_speed, double distance)
    -> double
  {
    return reachable_speed(next_speed, available_deceleration(params, here, next_speed), distance);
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
  const double slope = slope_at(ground, point);
  const double drive = std::min(drive_limits(ground.body, speed, slope).max_drive, ground.limits.max_acceleration);
  return std::min(params.max_acceleration, drive - road_load(ground.body, speed, slope));
}

auto available_deceleration(const SpeedProfileParams& params, const PathPoint& point, double speed) -> double
{
  if (not params.ground) { return params.max_deceleration; }
  const auto& ground = *params.ground;
  const double slope = slope_at(ground, point);
  const double brake = std::min(drive_limits(ground.body, speed, slope).max_brake, ground.limits.max_deceleration);
  return std::min(params.max_deceleration, brake + road_load(ground.body, speed, slope));
}

auto compute_speed_profile(const Path& path, const SpeedProfileParams& params) -> std::vector<double>
{
  const auto points = path.points();
  const auto count = points.size();
  std::vector<double> speeds;
  std::ranges::transform(points, std::back_inserter(speeds), [&](const PathPoint& point) {
    return curvature_limited_speed(point.curvature, params);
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
