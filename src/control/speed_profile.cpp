#include "control/speed_profile.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <iterator>
#include <limits>
#include <numeric>
#include <vector>

namespace control {

namespace {
  auto slope_at(const GroundCapability& ground, const PathPoint& point) -> double
  {
    return ground.terrain.slope_along(point.x, point.y, point.yaw);
  }

  auto mapped_surface_at(const GroundCapability& ground, const PathPoint& point) -> SurfaceCondition
  {
    if (not ground.ground_map) { return ground.surface.at(point.x, point.y); }
    const auto fused = ground.ground_map->at(point.x, point.y);
    return { .grip = fused.grip.value, .drag = fused.drag.value };
  }

}// namespace

namespace {
  // Whether the vehicle can move on at `point` on a surface: the drive has some acceleration left, and the brakes hold it.
  // It goes by the ground alone, without the grip ceiling, because that recovers with time.
  class CanMoveOn
  {
  public:
    CanMoveOn(const GroundCapability& ground, const PathPoint& point) : point_{ point }
    {
      params_.max_acceleration = std::numeric_limits<double>::infinity();
      params_.max_deceleration = std::numeric_limits<double>::infinity();
      params_.ground = ground;
      params_.ground->ground_map.reset();
      params_.ground->found_ground.reset();
      params_.ground->grip_ceiling.reset();
      params_.ground->surface = {};
    }

    auto operator()(const SurfaceCondition& surface) -> bool
    {
      constexpr double crawl_speed = 0.5;// [m/s]
      constexpr double least_acceleration = 0.75;// [m/s²] less gives a speed command that an autopilot does not start on
      params_.ground->surface.grip = surface.grip;
      params_.ground->surface.drag = surface.drag;
      return available_acceleration(params_, point_, crawl_speed, params_.ground->drive_grip_margin) >= least_acceleration
             and available_deceleration(params_, point_, crawl_speed) >= least_acceleration;
    }

  private:
    PathPoint point_;
    SpeedProfileParams params_{};
  };

  // The surface that the vehicle learned at `point`, but not so bad that it alone holds the vehicle there: then it is
  // the nearest surface toward the sensed one on which the vehicle moves on. A false slide could otherwise hold the
  // vehicle for good, because at rest it learns nothing more of the ground.
  // The sensed surface is that without what the vehicle learned. It can hold the vehicle.
  auto learned_but_passable(const GroundCapability& ground, const PathPoint& point, const FoundGround::Surface& surface)
    -> SurfaceCondition
  {
    const auto& [sensed, learned] = surface;
    if (learned.grip >= sensed.grip and learned.drag <= sensed.drag) { return learned; }
    CanMoveOn can_move_on{ ground, point };
    if (can_move_on(learned)) { return learned; }
    const auto toward_sensed = [&](double share) {
      return SurfaceCondition{ .grip = std::lerp(learned.grip, sensed.grip, share),
        .drag = std::lerp(learned.drag, sensed.drag, share) };
    };
    double too_little = 0.0;
    double enough = 1.0;
    constexpr int halvings = 6;
    for (int i = 0; i < halvings; ++i) {
      const double middle = std::midpoint(too_little, enough);
      (can_move_on(toward_sensed(middle)) ? enough : too_little) = middle;
    }
    return toward_sensed(enough);
  }
}// namespace

auto surface_at(const GroundCapability& ground, const PathPoint& point) -> SurfaceCondition
{
  const auto mapped = mapped_surface_at(ground, point);
  if (not ground.found_ground) { return mapped; }
  return learned_but_passable(ground, point, ground.found_ground->surface_at(point.x, point.y, mapped));
}

namespace {
  auto body_at(const GroundCapability& ground, const PathPoint& point) -> VehicleBody
  {
    auto body = with_surface(ground.body, surface_at(ground, point));
    body.rolling_resistance += ground.learned_resistance / standard_gravity;
    return body;
  }

  // [m/s²] The pull of gravity across the path, toward its left: the part of the tire force that a side slope needs.
  auto side_slope_pull(const GroundCapability& ground, const PathPoint& point) -> double
  {
    const double rise_to_left = ground.terrain.slope_along(point.x, point.y, point.yaw + std::numbers::pi / 2.0);
    return -standard_gravity * std::sin(std::atan(rise_to_left));
  }

  auto cos_pitch_at(const GroundCapability& ground, const PathPoint& point) -> double
  {
    const auto gradient = ground.terrain.gradient(point.x, point.y);
    return 1.0 / std::sqrt(1.0 + gradient.east * gradient.east + gradient.north * gradient.north);
  }

  // Total ground force per unit mass that the ground can take at `point`: μ·g·cos θ.
  auto grip_at(const GroundCapability& ground, const PathPoint& point) -> double
  {
    const double surface_grip =
      body_at(ground, point).traction_coefficient * standard_gravity * cos_pitch_at(ground, point);
    return std::min(surface_grip, ground.grip_ceiling.value_or(surface_grip));
  }

  // The part of `total` that is left on the friction circle after the vehicle uses `used` at right angles.
  auto remaining_grip(double total, double used) -> double { return std::sqrt(std::max(0.0, total * total - used * used)); }

  // Tire force across the path that cornering at `speed` needs, minus the pull of the side slope.
  auto cornering_demand(const GroundCapability& ground, const PathPoint& point, double speed) -> double
  {
    return std::abs(speed * speed * point.curvature - side_slope_pull(ground, point));
  }

  // Tire force across the path on one axle at `speed`: its share of the cornering force less the pull of the side slope,
  // and of the force that changes the yaw rate as the curvature changes (ṙ = v²·κ').
  auto axle_cornering_demand(const GroundCapability& ground, const PathPoint& point, double speed, const AxleShare& axle)
    -> double
  {
    const double speed_squared = speed * speed;
    return std::abs(axle.lateral * (speed_squared * point.curvature - side_slope_pull(ground, point))
                    + axle.yaw * speed_squared * point.curvature_rate);
  }

  // Grip of one axle while the vehicle passes the tire force `longitudinal_force` along the path.
  auto axle_grip(double grip, const AxleShare& axle, double longitudinal_force) -> double
  {
    return grip * std::max(0.0, axle.load + axle.load_transfer * longitudinal_force);
  }

  // Centripetal acceleration for the plan: the grip margin times the grip that holding speed and the side slope leave.
  // The pull of the side slope adds to that grip when it points into the turn, and takes from it when it points out.
  auto grip_limited_lateral_acceleration(const GroundCapability& ground, const PathPoint& point, double speed) -> double
  {
    const double hold = road_load(body_at(ground, point), speed, slope_at(ground, point));
    const double into_turn = point.curvature >= 0.0 ? side_slope_pull(ground, point) : -side_slope_pull(ground, point);
    return std::max(0.0, ground.grip_margin * (remaining_grip(grip_at(ground, point), hold) + into_turn));
  }

  // Fastest speed at which each axle carries its share of the cornering and of the change of yaw rate within the grip
  // margin of the grip that holding speed and the side slope leave it. Both cornering and the change of yaw rate grow
  // with v².
  auto axle_cornering_speed(const GroundCapability& ground, const PathPoint& point, double speed) -> double
  {
    const double hold = road_load(body_at(ground, point), speed, slope_at(ground, point));
    const double grip = grip_at(ground, point);
    const double pull = side_slope_pull(ground, point);
    double fastest = std::numeric_limits<double>::infinity();
    for (const auto& axle : axle_shares(*ground.axles, hold, grip).both()) {
      const double per_speed_squared = axle.lateral * point.curvature + axle.yaw * point.curvature_rate;
      if (std::abs(per_speed_squared) < 1e-12) { continue; }
      const double left = remaining_grip(axle_grip(grip, axle, hold), axle.longitudinal * hold);
      const double into_turn = (per_speed_squared >= 0.0 ? 1.0 : -1.0) * axle.lateral * pull;
      const double cornering = ground.grip_margin * std::max(0.0, left + into_turn);
      fastest = std::min(fastest, std::sqrt(cornering / std::abs(per_speed_squared)));
    }
    return fastest;
  }

  // Force across the path that cornering at `speed` asks of the sides: the cornering force less the pull of the side
  // slope.
  auto side_cornering_force(const GroundCapability& ground, const PathPoint& point, double speed) -> double
  {
    return speed * speed * point.curvature - side_slope_pull(ground, point);
  }

  // Fastest speed at which each side carries its share of the cornering force across it, and along it the difference
  // of the forces on the sides that changes the yaw rate as the curvature changes, within the grip margin of the grip
  // that holding speed and the side slope leave it. Both grow with v². The cornering force moves load between the
  // sides, so a few fixed-point steps find the speed.
  auto side_cornering_speed(const GroundCapability& ground, const PathPoint& point, double speed) -> double
  {
    const auto& vehicle = *ground.sides;
    const double hold = road_load(body_at(ground, point), speed, slope_at(ground, point));
    const double grip = grip_at(ground, point);
    const double pull = side_slope_pull(ground, point);
    const double into_turn = point.curvature >= 0.0 ? pull : -pull;
    const double radius_squared = yaw_radius_squared(vehicle);
    double fastest = speed;
    constexpr int refinements = 20;
    for (int i = 0; i < refinements; ++i) {
      const double lateral_force = side_cornering_force(ground, point, fastest);
      double next = std::numeric_limits<double>::infinity();
      for (const auto& side : side_shares(vehicle).both()) {
        const double share = side.share(lateral_force);
        const double per_speed_squared =
          std::hypot(share * point.curvature, side.moment * radius_squared * point.curvature_rate);
        if (per_speed_squared < 1e-12) { continue; }
        const double cornering = ground.grip_margin * share * std::max(0.0, remaining_grip(grip, hold) + into_turn);
        next = std::min(next, std::sqrt(cornering / per_speed_squared));
      }
      fastest = next;
    }
    return fastest;
  }

  // Drive (direction +1) or braking (direction −1) force that the sides can take at `point` while the vehicle corners at
  // `speed`, from `grip`. The side that first reaches its share of the grip, after its share of the cornering force
  // and the force that changes the yaw rate, sets the force.
  auto side_longitudinal_grip(
    const GroundCapability& ground, const PathPoint& point, double speed, double direction, double grip) -> double
  {
    const auto& vehicle = *ground.sides;
    const double lateral_force = side_cornering_force(ground, point, speed);
    const double yaw_moment = yaw_radius_squared(vehicle) * speed * speed * point.curvature_rate;
    const double left = remaining_grip(grip, lateral_force);
    double strongest = std::numeric_limits<double>::infinity();
    for (const auto& side : side_shares(vehicle).both()) {
      const double share = side.share(lateral_force);
      if (share <= 1e-9) { continue; }
      strongest = std::min(strongest, left - direction * side.moment * yaw_moment / share);
    }
    return std::max(0.0, strongest);
  }

  // Drive (direction +1) or braking (direction −1) force that the ground can take at `point` while the vehicle corners
  // at `speed`, from `fraction` of the grip.
  // With the axle layout, the axle that first reaches its share of the grip sets the force. The load transfer from that
  // force changes the grip of each axle, so a few fixed-point steps find it.
  auto longitudinal_grip(
    const GroundCapability& ground, const PathPoint& point, double speed, double direction, double fraction = 1.0)
    -> double
  {
    const double grip = fraction * grip_at(ground, point);
    if (ground.sides) { return side_longitudinal_grip(ground, point, speed, direction, grip); }
    double force = remaining_grip(grip, cornering_demand(ground, point, speed));
    if (not ground.axles) { return force; }
    constexpr int refinements = 6;
    for (int i = 0; i < refinements; ++i) {
      double strongest = std::numeric_limits<double>::infinity();
      for (const auto& axle : axle_shares(*ground.axles, direction * force, grip).both()) {
        if (axle.longitudinal <= 1e-9) { continue; }
        const double left =
          remaining_grip(axle_grip(grip, axle, direction * force), axle_cornering_demand(ground, point, speed, axle));
        strongest = std::min(strongest, left / axle.longitudinal);
      }
      force = strongest;
    }
    return force;
  }

  // The distance along the ground of a step of `map_distance` [m] in the map plane from `point`, along the path.
  auto along_slope(const SpeedProfileParams& params, const PathPoint& point, double map_distance) -> double
  {
    if (not params.ground) { return map_distance; }
    const double slope = slope_at(*params.ground, point);
    return map_distance * std::sqrt(1.0 + slope * slope);
  }

  // Speed after `distance` at constant `acceleration` (which can be negative). The minimum is zero.
  auto reachable_speed(double from_speed, double acceleration, double distance) -> double
  {
    return std::sqrt(std::max(0.0, from_speed * from_speed + 2.0 * acceleration * distance));
  }

  // Forward pass: the fastest speed that the vehicle can reach `distance` after `previous`, from `previous_speed`.
  auto accelerable_speed(const SpeedProfileParams& params, const PathPoint& previous, double previous_speed, double distance)
    -> double
  {
    return reachable_speed(
    previous_speed, available_acceleration(params, previous, previous_speed), along_slope(params, previous, distance));
  }
}// namespace

auto curvature_limited_speed(const PathPoint& point, const SpeedProfileParams& params) -> double
{
  const double magnitude = std::abs(point.curvature);
  const bool axle_aware = params.ground and params.ground->axles;
  const bool side_aware = params.ground and params.ground->sides;
  const bool turning =
    magnitude >= 1e-9 or ((axle_aware or side_aware) and std::abs(point.curvature_rate) >= 1e-12);
  if (not turning) { return params.cruise_speed; }
  double speed = magnitude >= 1e-9 ? std::min(params.cruise_speed, std::sqrt(params.max_lateral_acceleration / magnitude))
                                   : params.cruise_speed;
  if (not params.ground) { return speed; }
  const auto grip_limited = [&](double at_speed) {
    if (axle_aware) { return axle_cornering_speed(*params.ground, point, at_speed); }
    if (side_aware) { return side_cornering_speed(*params.ground, point, at_speed); }
    return std::sqrt(grip_limited_lateral_acceleration(*params.ground, point, at_speed) / magnitude);
  };
  // The road load, and thus the grip that is left for cornering, depends on speed. Iterate to a consistent speed.
  constexpr int refinements = 4;
  for (int i = 0; i < refinements; ++i) { speed = std::min(speed, grip_limited(speed)); }
  return speed;
}

auto brakeable_speed(const SpeedProfileParams& params, const PathPoint& here, double next_speed, double distance)
  -> double
{
  // The available braking depends on the speed at `here` (cornering and road load). Start from the next speed and
  // refine.
  constexpr int refinements = 3;
  const double ground_distance = along_slope(params, here, distance);
  double speed = reachable_speed(next_speed, available_deceleration(params, here, next_speed), ground_distance);
  for (int i = 0; i < refinements; ++i) {
    speed = std::min(speed, reachable_speed(next_speed, available_deceleration(params, here, speed), ground_distance));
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
      longitudinal_grip(ground, point, speed, 1.0, grip_fraction) });
  return std::min(params.max_acceleration, drive - road_load(body, speed, slope));
}

auto available_deceleration(const SpeedProfileParams& params, const PathPoint& point, double speed) -> double
{
  if (not params.ground) { return params.max_deceleration; }
  const auto& ground = *params.ground;
  const auto body = body_at(ground, point);
  const double slope = slope_at(ground, point);
  // Braking keeps the grip margin, because a vehicle that is faster than planned at a corner can slide off it. Drive
  // can use all the grip, because a vehicle that is slower than the plan is safe.
  const double brakes = std::min(drive_limits(body, speed, slope).max_brake, ground.limits.max_deceleration);
  const double grip = longitudinal_grip(ground, point, speed, -1.0, ground.grip_margin);
  const double load = road_load(body, speed, slope);
  const double held = std::min(brakes, grip) + load;
  // When even the full brakes cannot hold the descent, gravity accelerates the vehicle by the difference. When they
  // can, the plan brakes with its share of the brakes, or at least holds its speed.
  const double planned = held <= 0.0 ? held : std::max(0.0, std::min(ground.brake_margin * brakes, grip) + load);
  return std::min(params.max_deceleration, planned);
}

auto compute_speed_profile(const Path& path, const SpeedProfileParams& params, double end_speed) -> std::vector<double>
{
  const auto points = path.points();
  const auto count = points.size();
  std::vector<double> speeds;
  std::ranges::transform(points, std::back_inserter(speeds), [&](const PathPoint& point) {
    return curvature_limited_speed(point, params);
  });

  if (not path.is_closed()) {
    speeds.back() = std::min(speeds.back(), end_speed);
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

  // A closed path: the last sample is the same as the first. Thus iterate cyclically over the unique samples, with two
  // laps per pass, so that the limits propagate across the seam.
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
  // A closed path repeats its first sample as its last. Look ahead over the unique samples cyclically. On an open path,
  // the rest at the last sample is where the braking for the end stops, not where it starts: look ahead no farther
  // than the sample before it.
  const auto unique = closed ? planned.size() - 1 : planned.size();
  const auto ahead_of = [&](std::size_t i, std::size_t step) {
    return closed ? (i + step) % unique : std::min(i + step, std::max(unique, std::size_t{ 2 }) - 2);
  };
  // The drive that the plan applies at each sample: the acceleration to the next sample plus the road load.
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
    // Before braking can start, the drive changes from holding speed to the hardest braking in the plan during that
    // change. To find that braking, start from the change to the hardest braking on the path, then narrow the reach.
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

namespace {
  // What stops a vehicle at rest at `point`, where it moves at no more than `crawl_speed`:
  // - a descent, where the brakes cannot hold the vehicle within the grip margin,
  // - a climb, where the load along the path needs more than the drive grip margin of the grip, or more than the drive,
  // - a side slope otherwise: the grip across the path, for the side slope and any turn, takes what the drive needs.
  auto impasse_at(const SpeedProfileParams& params, const PathPoint& point, double crawl_speed) -> Impasse
  {
    const auto& ground = *params.ground;
    const double along = slope_at(ground, point);
    if (available_deceleration(params, point, crawl_speed) < 0.0) {
      return { .distance = point.distance, .grade = along, .kind = ImpasseKind::descent };
    }
    const auto body = body_at(ground, point);
    const double load = road_load(body, crawl_speed, along);
    const double drive = std::min(drive_limits(body, crawl_speed, along).max_drive, ground.limits.max_acceleration);
    if (load > ground.drive_grip_margin * grip_at(ground, point) or load > drive) {
      return { .distance = point.distance, .grade = along, .kind = ImpasseKind::climb };
    }
    const double across = ground.terrain.slope_along(point.x, point.y, point.yaw + std::numbers::pi / 2.0);
    return { .distance = point.distance, .grade = across, .kind = ImpasseKind::side_slope };
  }
}// namespace

namespace {
  // Where the vehicle tips on the slope, at its heading along the path: over its rear edge on a climb, its front edge
  // on a descent, or its side on a side slope. Momentum does not carry the vehicle past it.
  auto tip_at(const SpeedProfileParams& params, const PathPoint& point) -> std::optional<Impasse>
  {
    const auto& ground = *params.ground;
    if (not ground.tipping) { return std::nullopt; }
    const auto tip = tips_over(*ground.tipping, ground.terrain.gradient(point.x, point.y), point.yaw);
    if (not tip) { return std::nullopt; }
    if (*tip == Tip::sideways) {
      const double across = ground.terrain.slope_along(point.x, point.y, point.yaw + std::numbers::pi / 2.0);
      return Impasse{ .distance = point.distance, .grade = across, .kind = ImpasseKind::side_slope };
    }
    return Impasse{ .distance = point.distance,
      .grade = slope_at(ground, point),
      .kind = *tip == Tip::backward ? ImpasseKind::climb : ImpasseKind::descent };
  }

  // What stops a vehicle at `point` by itself: it tips, the drive cannot carry it up within the drive grip margin, or
  // the brakes cannot hold it.
  auto local_impasse(const SpeedProfileParams& params, const PathPoint& point, double crawl_speed) -> std::optional<Impasse>
  {
    if (auto tip = tip_at(params, point)) { return tip; }
    const bool stalls = available_acceleration(params, point, crawl_speed, params.ground->drive_grip_margin) < 0.0
                        or available_deceleration(params, point, crawl_speed) < 0.0;
    if (stalls) { return impasse_at(params, point, crawl_speed); }
    return std::nullopt;
  }

  struct TurnMiss
  {
    double progress{};// [m] from the start of the check, along the path, not wrapped
    Impasse impasse;
  };

  // A waypoint ahead of the start of the check, with its progress from the start.
  struct KnotAhead
  {
    double progress{};
    std::size_t index{};
  };

  auto knots_ahead(const Path& path, double start, double span) -> std::vector<KnotAhead>
  {
    std::vector<KnotAhead> ahead;
    const int laps = path.is_closed() ? 3 : 1;
    const auto knots = path.knots();
    for (int lap = 0; lap < laps; ++lap) {
      for (std::size_t index = 0; index < knots.size(); ++index) {
        const double progress = knots[index].distance + lap * path.length() - start;
        if (progress >= 0.0 and progress <= span) { ahead.push_back({ .progress = progress, .index = index }); }
      }
    }
    std::ranges::sort(ahead, {}, &KnotAhead::progress);
    return ahead;
  }

  // The tightest curvature of the path in the `window` [m] before `distance`.
  auto tightest_before(const Path& path, double distance, double window) -> double
  {
    double tightest = 0.0;
    for (double back = 0.0; back <= window; back += path.spacing()) {
      const auto point = path.sample(path.is_closed() ? distance - back : std::max(0.0, distance - back));
      if (std::abs(point.curvature) > std::abs(tightest)) { tightest = point.curvature; }
    }
    return tightest;
  }

  // The first waypoint after `start` that the vehicle passes farther than the turn tolerance from, when it drives the
  // path within its tightest turn (Path::within_turning_radius). A closed path is checked for two laps.
  auto first_turn_miss(const Path& path, const SpeedProfileParams& params, double start) -> std::optional<TurnMiss>
  {
    const double radius = params.min_turning_radius;
    const auto driven = path.within_turning_radius(radius);
    const double span = path.is_closed() ? 2.0 * path.length() : path.length() - start;
    for (const auto& item : knots_ahead(path, start, span)) {
      const auto& knot = driven.knots()[item.index];
      if (knot.kind != WaypointKind::required) { continue; }
      const auto passing = driven.sample(knot.distance);
      const double miss = std::hypot(passing.x - knot.x, passing.y - knot.y);
      if (miss <= params.turn_tolerance) { continue; }
      const double distance = path.knots()[item.index].distance;
      return TurnMiss{ .progress = item.progress,
        .impasse = { .distance = distance,
          .grade = 0.0,
          .kind = ImpasseKind::turn,
          .curvature = tightest_before(path, distance, std::numbers::pi * radius),
          .miss = miss } };
    }
    return std::nullopt;
  }
}// namespace

auto on_passable_ground(SpeedProfileParams params) -> SpeedProfileParams
{
  if (params.ground and params.ground->ground_map) {
    params.ground->ground_map = costmap::passability_map(params.ground->ground_map);
  }
  return params;
}

auto find_impasse(const Path& path, const SpeedProfileParams& profile, double start_distance) -> std::optional<Impasse>
{
  const auto params = on_passable_ground(profile);
  const auto points = path.points();
  // A closed path repeats its first sample as its last. Drive the unique samples cyclically.
  const auto unique = path.is_closed() ? points.size() - 1 : points.size();
  const auto start = std::min(
    static_cast<std::size_t>(std::lround(path.normalize_distance(start_distance) / path.spacing())), unique - 1);
  const auto steps = path.is_closed() ? 2 * unique : unique - 1 - start;
  const auto turn = params.min_turning_radius > 0.0
                      ? first_turn_miss(path, params, static_cast<double>(start) * path.spacing())
                      : std::nullopt;
  if (not params.ground) {
    return turn ? std::optional{ turn->impasse } : std::nullopt;
  }
  const auto planned = compute_speed_profile(path, params);
  const double ds = path.length() / static_cast<double>(points.size() - 1);
  constexpr double at_rest = 1e-6;
  constexpr double crawl_speed = 0.5;
  double speed = 0.0;
  for (std::size_t step = start + 1; step <= start + steps; ++step) {
    if (turn and static_cast<double>(step - start) * ds >= turn->progress) { return turn->impasse; }
    const auto i = step % unique;
    const auto& previous = points[(step - 1) % unique];
    // Judge the load at rolling speed. At rest the load excludes rolling resistance, but a moving vehicle always has
    // it.
    if (const auto tip = tip_at(params, points[i])) { return tip; }
    const double rolling_speed = std::max(speed, crawl_speed);
    const double drive = available_acceleration(params, previous, rolling_speed, params.ground->drive_grip_margin);
    speed = std::min(planned[i], reachable_speed(speed, drive, along_slope(params, previous, ds)));
    const bool at_end = not path.is_closed() and i == unique - 1;
    if (speed > at_rest or at_end) { continue; }
    // The plan can rest before the place that stops it (the drive swing before a cliff). Report that place.
    for (std::size_t ahead = step; ahead <= start + steps; ++ahead) {
      if (turn and static_cast<double>(ahead - start) * ds >= turn->progress) { return turn->impasse; }
      if (const auto cause = local_impasse(params, points[ahead % unique], crawl_speed)) { return cause; }
    }
    return impasse_at(params, points[i], crawl_speed);
  }
  return turn ? std::optional{ turn->impasse } : std::nullopt;
}

}// namespace control
