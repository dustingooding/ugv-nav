#include "control/speed_profile.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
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
    const double surface_grip = body_at(ground, point).traction_coefficient * standard_gravity * cos_pitch;
    return std::min(surface_grip, ground.grip_ceiling.value_or(surface_grip));
  }

  // What is left of `total` on the friction circle once `used` of it is spent at right angles.
  auto remaining_grip(double total, double used) -> double { return std::sqrt(std::max(0.0, total * total - used * used)); }

  // Gravity's pull across the path, toward its left: a side slope's share of what the tyres hold [m/s²].
  auto side_slope_pull(const GroundCapability& ground, const PathPoint& point) -> double
  {
    const double rise_to_left = ground.terrain.slope_along(point.x, point.y, point.yaw + std::numbers::pi / 2.0);
    return -standard_gravity * std::sin(std::atan(rise_to_left));
  }

  // Tyre force across the path that cornering at `speed` takes, net of the side slope's pull.
  auto cornering_demand(const GroundCapability& ground, const PathPoint& point, double speed) -> double
  {
    return std::abs(speed * speed * point.curvature - side_slope_pull(ground, point));
  }

  // Centripetal acceleration the plan may corner with: the grip margin of what holding speed leaves, plus the side
  // slope's pull where it points into the turn (less where it points out).
  auto grip_limited_lateral_acceleration(const GroundCapability& ground, const PathPoint& point, double speed) -> double
  {
    const double hold = road_load(body_at(ground, point), speed, slope_at(ground, point));
    const double into_turn = point.curvature >= 0.0 ? side_slope_pull(ground, point) : -side_slope_pull(ground, point);
    return std::max(0.0, ground.grip_margin * remaining_grip(grip_at(ground, point), hold) + into_turn);
  }

  // Drive or braking force the ground can take at `point` while cornering at `speed`, out of `fraction` of its grip.
  auto longitudinal_grip(const GroundCapability& ground, const PathPoint& point, double speed, double fraction = 1.0)
    -> double
  {
    return remaining_grip(fraction * grip_at(ground, point), cornering_demand(ground, point, speed));
  }

  // Speed after `distance` at constant `acceleration` (which may be negative), never below zero.
  auto reachable_speed(double from_speed, double acceleration, double distance) -> double
  {
    return std::sqrt(std::max(0.0, from_speed * from_speed + 2.0 * acceleration * distance));
  }

  // Forward pass: the fastest speed reachable `distance` beyond `previous` when leaving it at `previous_speed`.
  auto accelerable_speed(const SpeedProfileParams& params, const PathPoint& previous, double previous_speed, double distance)
    -> double
  {
    return reachable_speed(previous_speed, available_acceleration(params, previous, previous_speed), distance);
  }
}// namespace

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

auto available_acceleration(const SpeedProfileParams& params, const PathPoint& point, double speed, double grip_fraction)
  -> double
{
  if (not params.ground) { return params.max_acceleration; }
  const auto& ground = *params.ground;
  const auto body = body_at(ground, point);
  const double slope = slope_at(ground, point);
  const double drive = std::min(
    { drive_limits(body, speed, slope).max_drive,
      ground.limits.max_acceleration,
      longitudinal_grip(ground, point, speed, grip_fraction) });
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
  const double brakes = std::min(drive_limits(body, speed, slope).max_brake, ground.limits.max_deceleration);
  const double grip = longitudinal_grip(ground, point, speed, ground.grip_margin);
  const double load = road_load(body, speed, slope);
  const double held = std::min(brakes, grip) + load;
  // Where even the whole of the brakes cannot hold the descent, gravity speeds the vehicle up by what it outpulls
  // them; where they can, the plan brakes with its share of them, or at least holds its speed.
  const double planned = held <= 0.0 ? held : std::max(0.0, std::min(ground.brake_margin * brakes, grip) + load);
  return std::min(params.max_deceleration, planned);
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
    allow_for_drive_swing(params, points, speeds, path.spacing(), false);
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
  allow_for_drive_swing(params, points, speeds, path.spacing(), true);
  speeds.back() = speeds.front();
  return speeds;
}

void allow_for_drive_swing(const SpeedProfileParams& params,
  std::span<const PathPoint> points,
  std::vector<double>& speeds,
  double spacing,
  bool closed)
{
  if (not params.ground or params.drive_swing_rate <= 0.0 or speeds.size() < 2 or spacing <= 0.0) { return; }
  const auto& ground = *params.ground;
  const auto planned = speeds;
  // Closed paths repeat their first sample as their last: look ahead over the unique samples cyclically.
  const auto unique = closed ? planned.size() - 1 : planned.size();
  const auto ahead_of = [&](std::size_t i, std::size_t step) {
    return closed ? (i + step) % unique : std::min(i + step, unique - 1);
  };
  // The drive the plan has the vehicle apply at each sample: its acceleration to the next plus the road load.
  std::vector<double> holding(unique);
  std::vector<double> braking(unique);
  for (std::size_t i = 0; i < unique; ++i) {
    const double load = road_load(body_at(ground, points[i]), planned[i], slope_at(ground, points[i]));
    const double next = planned[ahead_of(i, 1)];
    const double acceleration = (next * next - planned[i] * planned[i]) / (2.0 * spacing);
    holding[i] = std::max(0.0, load);
    braking[i] = std::max(0.0, -(acceleration + load));
  }
  const double hardest_anywhere = *std::ranges::max_element(braking);
  for (std::size_t i = 0; i < unique; ++i) {
    // Before braking can start, the drive swings from holding speed here to the hardest braking the plan asks for
    // while it swings: found by narrowing the reach from the swing to the hardest braking anywhere.
    const auto reach_for = [&](double hardest) {
      return static_cast<std::size_t>(std::ceil(planned[i] * (holding[i] + hardest) / params.drive_swing_rate / spacing));
    };
    std::size_t reach = reach_for(hardest_anywhere);
    constexpr int narrowings = 4;
    for (int narrowing = 0; narrowing < narrowings; ++narrowing) {
      double hardest = 0.0;
      for (std::size_t step = 0; step <= reach; ++step) { hardest = std::max(hardest, braking[ahead_of(i, step)]); }
      reach = reach_for(hardest);
    }
    for (std::size_t step = 1; step <= reach; ++step) { speeds[i] = std::min(speeds[i], planned[ahead_of(i, step)]); }
  }
}

auto find_impasse(const Path& path, const SpeedProfileParams& params) -> std::optional<Impasse>
{
  if (not params.ground) { return std::nullopt; }
  const auto planned = compute_speed_profile(path, params);
  const auto points = path.points();
  constexpr double at_rest = 1e-6;
  constexpr double crawl_speed = 0.5;
  // Closed paths repeat their first sample as their last: drive the unique samples cyclically.
  const auto unique = path.is_closed() ? points.size() - 1 : points.size();
  const auto steps = path.is_closed() ? 2 * unique : unique - 1;
  double speed = 0.0;
  for (std::size_t step = 1; step <= steps; ++step) {
    const auto i = step % unique;
    const auto& previous = points[(step - 1) % unique];
    const double ds = path.length() / static_cast<double>(points.size() - 1);
    // Judged rolling: at rest the load leaves out rolling resistance, which a vehicle making headway always pays.
    const double rolling_speed = std::max(speed, crawl_speed);
    const double drive = available_acceleration(params, previous, rolling_speed, params.ground->drive_grip_margin);
    speed = std::min(planned[i], reachable_speed(speed, drive, ds));
    const bool at_end = not path.is_closed() and i == unique - 1;
    if (speed > at_rest or at_end) { continue; }
    const auto& point = points[i];
    const double drive_at_crawl = available_acceleration(params, point, crawl_speed, params.ground->drive_grip_margin);
    const auto kind = drive_at_crawl < 0.0 ? ImpasseKind::climb : ImpasseKind::descent;
    return Impasse{ .distance = point.distance, .grade = slope_at(*params.ground, point), .kind = kind };
  }
  return std::nullopt;
}

}// namespace control
