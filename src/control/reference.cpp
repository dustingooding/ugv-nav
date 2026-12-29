#include "control/reference.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <iterator>
#include <limits>
#include <utility>
#include <vector>

#include "control/angles.hpp"

namespace control {

auto make_heading_reference(const VehicleState& state, const HeadingSpeedCommand& command, int steps, double dt)
  -> ReferenceTrajectory
{
  ReferenceTrajectory reference{ .points = {}, .tracking = TrackingMode::heading_speed };
  for (int k = 0; k <= steps; ++k) {
    const double traveled = command.speed * dt * k;
    reference.points.push_back({ .x = state.x + traveled * std::cos(command.heading),
      .y = state.y + traveled * std::sin(command.heading),
      .yaw = command.heading,
      .speed = command.speed,
      .curvature = 0.0 });
  }
  return reference;
}

namespace {
  auto point_on_heading(const VehicleState& state, double heading, double distance) -> PathPoint
  {
    return { .x = state.x + distance * std::cos(heading),
      .y = state.y + distance * std::sin(heading),
      .yaw = heading,
      .distance = distance };
  }

  // The profile on the ground that the vehicle found, where it found any.
  auto on_found_ground(SpeedProfileParams profile, const VehicleCondition& condition) -> SpeedProfileParams
  {
    if (condition.found_ground and profile.ground) { profile.ground->found_ground = condition.found_ground; }
    return profile;
  }

  // A profile at one point of the path after another. The plan asks for the surface at a point many times, and the found
  // ground is slow to read, so this reads it once for each point.
  class ProfileAtPoint
  {
  public:
    explicit ProfileAtPoint(const SpeedProfileParams& profile) : profile_{ profile }, at_point_{ profile }
    {
      if (not reads_found_ground()) { return; }
      at_point_.ground->found_ground.reset();
      at_point_.ground->ground_map.reset();
      at_point_.ground->surface = {};
    }

    // The profile for the ground at `point`. It holds until the next call.
    auto operator()(const PathPoint& point) -> const SpeedProfileParams&
    {
      if (reads_found_ground()) {
        const auto surface = surface_at(*profile_.ground, point);
        at_point_.ground->surface.grip = surface.grip;
        at_point_.ground->surface.drag = surface.drag;
      }
      return at_point_;
    }

  private:
    [[nodiscard]] auto reads_found_ground() const -> bool { return profile_.ground and profile_.ground->found_ground; }

    const SpeedProfileParams& profile_;
    SpeedProfileParams at_point_;
  };

  // The braking limits of a stop of `kind`, within the learned grip.
  auto stop_limits(SpeedProfileParams profile, StopKind kind, std::optional<double> learned_grip) -> SpeedProfileParams
  {
    if (not profile.ground) { return profile; }
    auto& ground = *profile.ground;
    if (learned_grip) { ground.grip_ceiling = *learned_grip; }
    if (kind == StopKind::urgent) {
      profile.max_deceleration = std::numeric_limits<double>::infinity();
      ground.brake_margin = 1.0;
      ground.grip_margin = ground.drive_grip_margin;
    }
    return profile;
  }

  // A reference that slows from `start_speed` at the deceleration that `limits` allow at each point, and stands when it
  // reaches zero. `ceiling` caps the speed at each distance along the way, where the brakes can hold the vehicle.
  // Where they cannot, the speed increases as gravity forces it.
  auto walk_stop(const std::function<PathPoint(double)>& point_at,
    const std::function<double(double)>& ceiling,
    const SpeedProfileParams& limits,
    double start_speed,
    TrackingMode tracking,
    int steps,
    double dt) -> ReferenceTrajectory
  {
    ReferenceTrajectory reference{ .points = {}, .tracking = tracking };
    double distance = 0.0;
    double previous_yaw = 0.0;
    double speed = std::max(0.0, start_speed);
    ProfileAtPoint limits_at{ limits };
    for (int k = 0; k <= steps; ++k) {
      const auto point = point_at(distance);
      const double yaw = k == 0 ? point.yaw : unwrap_near(point.yaw, previous_yaw);
      previous_yaw = yaw;
      const auto& here = limits_at(point);
      if (available_deceleration(here, point, speed) >= 0.0) { speed = std::min(speed, ceiling(distance)); }
      reference.points.push_back(
        { .x = point.x, .y = point.y, .yaw = yaw, .speed = speed, .curvature = point.curvature });
      distance += speed * dt;
      speed = std::max(0.0, speed - available_deceleration(here, point, speed) * dt);
    }
    return reference;
  }
}// namespace

auto make_heading_stop_reference(const VehicleState& state,
  double heading,
  const SpeedProfileParams& profile,
  const VehicleCondition& condition,
  StopKind kind,
  int steps,
  double dt) -> ReferenceTrajectory
{
  return walk_stop([&](double distance) { return point_on_heading(state, heading, distance); },
    [](double) { return std::numeric_limits<double>::infinity(); },
    stop_limits(profile, kind, condition.learned_grip),
    condition.measured_speed.value_or(state.speed),
    TrackingMode::heading_speed,
    steps,
    dt);
}

namespace {
  constexpr double heading_envelope_spacing = 0.1;// [m]

  // The fastest speed at each distance on a heading from which the planned braking brings the vehicle to rest at
  // `stop_at`: entry i is at stop_at − i · heading_envelope_spacing. It ends past `enough_speed` or at the vehicle.
  auto heading_stop_envelope(const VehicleState& state,
    double heading,
    const SpeedProfileParams& limits,
    double stop_at,
    double enough_speed) -> std::vector<double>
  {
    std::vector<double> envelope{ 0.0 };
    ProfileAtPoint limits_at{ limits };
    for (double distance = stop_at - heading_envelope_spacing;
         distance > -heading_envelope_spacing and envelope.back() <= enough_speed;
         distance -= heading_envelope_spacing) {
      const auto point = point_on_heading(state, heading, distance);
      envelope.push_back(brakeable_speed(limits_at(point), point, envelope.back(), heading_envelope_spacing));
    }
    return envelope;
  }
}// namespace

auto make_heading_approach_reference(const VehicleState& state,
  const HeadingSpeedCommand& command,
  const SpeedProfileParams& profile,
  const VehicleCondition& condition,
  int steps,
  double dt) -> ReferenceTrajectory
{
  const double stop_at = std::max(0.0, condition.stop_at.value_or(0.0));
  const auto limits = stop_limits(profile, StopKind::comfortable, condition.learned_grip);
  const auto envelope = heading_stop_envelope(state, command.heading, limits, stop_at, command.speed);
  const auto speed_at = [&](double distance) {
    const double before = (stop_at - distance) / heading_envelope_spacing;
    if (before <= 0.0) { return 0.0; }
    const auto index = static_cast<std::size_t>(before);
    if (index + 1 >= envelope.size()) { return command.speed; }
    return std::min(command.speed, std::lerp(envelope[index], envelope[index + 1], before - static_cast<double>(index)));
  };
  ReferenceTrajectory reference{ .points = {}, .tracking = TrackingMode::heading_speed };
  double distance = 0.0;
  for (int k = 0; k <= steps; ++k) {
    const auto point = point_on_heading(state, command.heading, distance);
    const double speed = speed_at(distance);
    reference.points.push_back({ .x = point.x, .y = point.y, .yaw = point.yaw, .speed = speed, .curvature = 0.0 });
    distance += speed * dt;
  }
  return reference;
}

auto stoppable_speed(const VehicleState& state,
  double heading,
  const SpeedProfileParams& profile,
  std::optional<double> learned_grip,
  double distance,
  double most) -> double
{
  const auto limits = stop_limits(profile, StopKind::comfortable, learned_grip);
  return std::min(most, heading_stop_envelope(state, heading, limits, distance, most).back());
}

auto make_hold_reference(const VehicleState& state, double yaw, int steps) -> ReferenceTrajectory
{
  ReferenceTrajectory reference{ .points = {}, .tracking = TrackingMode::hold };
  for (int k = 0; k <= steps; ++k) {
    reference.points.push_back({ .x = state.x, .y = state.y, .yaw = yaw, .speed = 0.0, .curvature = 0.0 });
  }
  return reference;
}

namespace {
  auto knot_waypoints(const Path& path) -> std::vector<Waypoint>
  {
    std::vector<Waypoint> waypoints;
    std::ranges::transform(path.knots(), std::back_inserter(waypoints), [](const auto& knot) {
      return Waypoint{ .x = knot.x, .y = knot.y, .kind = knot.kind };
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
  : path_{ Path::through_waypoints(waypoints, closure).within_turning_radius(profile.min_turning_radius) },
    waypoints_{ knot_waypoints(path_) }, waypoint_distances_{ knot_distances(path_) },
    speeds_{ compute_speed_profile(path_, profile) }, profile_{ profile }
{}

Course::Course(Path path, const SpeedProfileParams& profile, double end_speed)
  : path_{ std::move(path) }, speeds_{ compute_speed_profile(path_, profile, end_speed) }, profile_{ profile }
{}

auto Course::along(Path path, const SpeedProfileParams& profile, double end_speed) -> Course
{
  return Course{ std::move(path), profile, end_speed };
}

auto narrower(std::optional<double> first, std::optional<double> second) -> std::optional<double>
{
  return first and second ? std::min(*first, *second) : (first ? first : second);
}

void Course::set_speed_profile(const SpeedProfileParams& profile)
{
  if (profile.min_turning_radius != profile_.min_turning_radius) {
    path_ = Path::through_waypoints(waypoints_, path_closure(path_.is_closed()))
              .within_turning_radius(profile.min_turning_radius);
    waypoint_distances_ = knot_distances(path_);
  }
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
  // The profile on the ground that the vehicle found, with the learned grip as the most grip anywhere.
  auto profile_for(SpeedProfileParams profile, const VehicleCondition& condition) -> SpeedProfileParams
  {
    profile = on_found_ground(std::move(profile), condition);
    if (condition.learned_grip and profile.ground) { profile.ground->grip_ceiling = *condition.learned_grip; }
    return profile;
  }

  // A reference along a route, from its points and its planned speed at each distance.
  // - With a measured speed, the reference starts at that speed and increases toward the plan at the available
  //   acceleration of `drive_profile`. The drive for it stays within the drive grip margin of the grip that
  //   `drive_profile` allows, after the cornering and the pull of a side slope: the controller can then follow it
  //   without a turn off the path to free grip.
  // - Where gravity pulls harder than the full brakes, the reference speed increases at least as fast as gravity
  //   forces. A slower reference could make the vehicle turn across the slope to lose speed.
  auto walk_reference(const std::function<PathPoint(double)>& point_at,
    const std::function<double(double)>& planned_speed,
    const SpeedProfileParams& profile,
    const SpeedProfileParams& drive_profile,
    std::optional<double> measured_speed,
    int steps,
    double dt) -> ReferenceTrajectory
  {
    ReferenceTrajectory reference{ .points = {}, .tracking = TrackingMode::position };
    double distance = 0.0;
    double previous_yaw = 0.0;
    std::optional<double> ramp = measured_speed.transform([](double speed) { return std::max(0.0, speed); });
    std::optional<double> slowest = ramp;// the lowest speed that the brakes can give at this point
    auto full_brakes = profile;// the full brake limit, without the plan's brake margin
    if (full_brakes.ground) { full_brakes.ground->brake_margin = 1.0; }
    ProfileAtPoint full_brakes_at{ full_brakes };
    ProfileAtPoint drive_at{ drive_profile };
    const double drive_grip_fraction = drive_profile.ground ? drive_profile.ground->drive_grip_margin : 1.0;
    for (int k = 0; k <= steps; ++k) {
      const auto point = point_at(distance);
      const double yaw = k == 0 ? point.yaw : unwrap_near(point.yaw, previous_yaw);
      previous_yaw = yaw;
      double speed = planned_speed(distance);
      if (ramp) {
        speed = std::min(speed, *ramp);
        const auto& brakes = full_brakes_at(point);
        if (available_deceleration(brakes, point, *slowest) < 0.0) { speed = std::max(speed, *slowest); }
        ramp = std::max(0.0, speed + available_acceleration(drive_at(point), point, speed, drive_grip_fraction) * dt);
        slowest = std::max(0.0, speed - available_deceleration(brakes, point, speed) * dt);
      }
      reference.points.push_back(
        { .x = point.x, .y = point.y, .yaw = yaw, .speed = speed, .curvature = point.curvature });
      distance += speed * dt;
    }
    return reference;
  }
}// namespace

// The fastest speed at each distance from which the planned braking brings the vehicle to rest at `stop_at`: entry i
// is at stop_at − i · spacing. It ends where it no longer limits the plan (above the cruise speed) or at
// `start_distance`.
auto Course::stop_envelope(double start_distance, double stop_at, const SpeedProfileParams& params) const
  -> std::vector<double>
{
  const double spacing = path_.spacing();
  std::vector<double> envelope{ 0.0 };
  ProfileAtPoint params_at{ params };
  for (double distance = stop_at - spacing; distance > start_distance - spacing and envelope.back() <= params.cruise_speed;
       distance -= spacing) {
    const auto point = path_.sample(distance);
    envelope.push_back(brakeable_speed(params_at(point), point, envelope.back(), spacing));
  }
  return envelope;
}

auto Course::planned_speed_from(double start_distance, const VehicleCondition& condition) const
  -> std::function<double(double)>
{
  const bool replan = (condition.learned_grip or condition.found_ground) and profile_.ground;
  // The replan uses the samples of the path, from the last one at or before the start.
  const double replanned_from = std::max(0.0, std::floor(start_distance / path_.spacing()) * path_.spacing());
  auto replanned = replan ? speeds_for(replanned_from, condition) : Replan{};
  auto envelope = condition.stop_at
                    ? stop_envelope(start_distance, *condition.stop_at, profile_for(profile_, condition))
                    : std::vector<double>{};
  return [this,
           replanned_from,
           scale = condition.speed_scale,
           stop_at = condition.stop_at,
           replanned = std::move(replanned),
           envelope = std::move(envelope)](double distance) {
    double speed = scale * speed_at(distance);
    if (const auto& speeds = replanned.speeds; not speeds.empty()) {
      const double ahead = std::max(0.0, distance - replanned_from) / path_.spacing();
      const auto index = std::min(static_cast<std::size_t>(ahead), speeds.size() - 2);
      const double t = std::clamp(ahead - static_cast<double>(index), 0.0, 1.0);
      const double planned = speeds[index] + t * (speeds[index + 1] - speeds[index]);
      const bool within_replan = ahead <= static_cast<double>(speeds.size() - 1);
      if (replanned.raised and within_replan) { speed = std::max(speed, scale * planned); }
      speed = std::min(speed, planned);
    }
    if (stop_at) {
      const double before = (*stop_at - distance) / path_.spacing();
      if (before <= 0.0) { return 0.0; }
      const auto index = static_cast<std::size_t>(before);
      if (index + 1 < envelope.size()) {
        const double t = before - static_cast<double>(index);
        speed = std::min(speed, envelope[index] + t * (envelope[index + 1] - envelope[index]));
      }
    }
    return speed;
  };
}

auto Course::reference_from(double start_distance, int steps, double dt, const VehicleCondition& condition) const
  -> ReferenceTrajectory
{
  const auto along_path = [this, start_distance](double traveled) {
    const double distance = start_distance + traveled;
    return path_.is_closed() ? distance : std::min(distance, path_.length());
  };
  const auto planned_speed = planned_speed_from(start_distance, condition);
  return walk_reference([&](double traveled) { return path_.sample(along_path(traveled)); },
    [&](double traveled) { return planned_speed(along_path(traveled)); },
    on_found_ground(profile_, condition),
    profile_for(profile_, condition),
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

  const auto along_path = [this, join_distance, &rejoin](double traveled) {
    const double distance = join_distance + traveled - rejoin.length();
    return path_.is_closed() ? distance : std::min(distance, path_.length());
  };
  const auto params = profile_for(profile_, condition);
  const auto planned_speed = planned_speed_from(join_distance, condition);
  return walk_reference(
    [&](double traveled) {
      return traveled < rejoin.length() ? rejoin.sample(traveled) : path_.sample(along_path(traveled));
    },
    [&](double traveled) {
      if (traveled >= rejoin.length()) { return planned_speed(along_path(traveled)); }
      return std::min(planned_speed(join_distance), curvature_limited_speed(rejoin.sample(traveled), params));
    },
    on_found_ground(profile_, condition),
    params,
    condition.measured_speed,
    steps,
    dt);
}

auto Course::stopping_reference(double start_distance,
  int steps,
  double dt,
  const VehicleCondition& condition,
  StopKind kind) const -> ReferenceTrajectory
{
  const auto along_path = [this, start_distance](double traveled) {
    const double distance = start_distance + traveled;
    return path_.is_closed() ? distance : std::min(distance, path_.length());
  };
  const auto planned_speed = planned_speed_from(start_distance, condition);
  return walk_stop([&](double traveled) { return path_.sample(along_path(traveled)); },
    [&](double traveled) { return planned_speed(along_path(traveled)); },
    stop_limits(on_found_ground(profile_, condition), kind, condition.learned_grip),
    condition.measured_speed.value_or(speed_at(start_distance)),
    TrackingMode::position,
    steps,
    dt);
}

auto Course::stops_in_time(double start_distance, const VehicleCondition& condition) const -> bool
{
  if (not condition.stop_at or not condition.measured_speed) { return true; }
  const auto envelope = stop_envelope(start_distance, *condition.stop_at, profile_for(profile_, condition));
  return envelope.back() > profile_.cruise_speed or *condition.measured_speed <= envelope.back();
}

auto learned_ground(const GroundEstimate& estimate) -> LearnedGround
{
  return { .grip = estimate.grip, .resistance = std::max(0.0, estimate.resistance) };
}

auto within_learned(SpeedProfileParams profile, const LearnedGround& learned) -> SpeedProfileParams
{
  if (profile.ground) {
    if (learned.grip) { profile.ground->grip_ceiling = learned.grip; }
    profile.ground->learned_resistance = learned.resistance;
  }
  return profile;
}

auto Course::impasse_from(double start_distance, const LearnedGround& learned) const -> std::optional<Impasse>
{
  return find_impasse(path_, within_learned(profile_, learned), start_distance);
}

// The distance in which the vehicle can need to stop from cruise. The walk spends the kinetic energy at cruise against
// the braking that each part of the path allows. On a descent, gravity takes much of that braking.
auto Course::stopping_distance(const SpeedProfileParams& params, double start_distance) const -> double
{
  constexpr double least_planned_braking = 0.05;// [m/s²] keeps the look-ahead finite where no braking is left
  const double spacing = path_.spacing();
  double energy = 0.5 * params.cruise_speed * params.cruise_speed;
  double distance = 0.0;
  ProfileAtPoint params_at{ params };
  while (energy > 0.0 and distance < path_.length()) {
    const auto point = path_.sample(start_distance + distance);
    const double speed = std::sqrt(2.0 * energy);
    energy -= std::max(least_planned_braking, available_deceleration(params_at(point), point, speed)) * spacing;
    distance += spacing;
  }
  return std::min(distance, path_.length());
}

auto Course::is_better_at(double distance, const GroundCapability& on_found_ground) const -> bool
{
  constexpr double least_gain = 0.05;// of the grip left on the ground of the map: less makes no clear difference
  // What the tires can hold after the rolling resistance, as a multiple of the weight.
  const auto grip_left = [&](const SurfaceCondition& surface) {
    const auto body = with_surface(on_found_ground.body, surface);
    return body.traction_coefficient - body.rolling_resistance;
  };
  const auto point = path_.sample(distance);
  const double on_map = grip_left(profile_.ground->surface.at(point.x, point.y));
  return grip_left(surface_at(on_found_ground, point)) > on_map + least_gain * std::abs(on_map);
}

auto Course::gains_speed_from_better(double distance, const GroundCapability& on_found_ground) const -> bool
{
  const double spacing = path_.spacing();
  for (double back = spacing; back < path_.length(); back += spacing) {
    const double before = distance - back;
    if (not path_.is_closed() and before < 0.0) { return false; }
    if (is_better_at(before, on_found_ground)) { return true; }
    if (speed_at(before) >= speed_at(before + spacing)) { return false; }
  }
  return false;
}

auto Course::speeds_for(double first_sample, const VehicleCondition& condition) const -> Replan
{
  const auto params = profile_for(profile_, condition);
  const double spacing = path_.spacing();
  auto samples = static_cast<std::size_t>(std::ceil(stopping_distance(params, first_sample) / spacing)) + 2;
  if (not path_.is_closed()) {
    // One sample at the end of the path: allow_for_drive_swing takes only the last sample as the rest at the end.
    const auto to_end = static_cast<std::size_t>(std::lround((path_.length() - first_sample) / spacing)) + 1;
    samples = std::clamp<std::size_t>(to_end, 2, samples);
  }

  std::vector<double> distances;
  for (std::size_t i = 0; i < samples; ++i) {
    const double distance = first_sample + static_cast<double>(i) * spacing;
    distances.push_back(path_.is_closed() ? distance : std::min(distance, path_.length()));
  }
  const auto is_better = [&](double distance) { return is_better_at(distance, *params.ground); };
  const bool raised = condition.found_ground
                      and (std::ranges::any_of(distances, is_better) or gains_speed_from_better(first_sample, *params.ground));

  ProfileAtPoint params_at{ params };
  std::vector<PathPoint> points;
  std::vector<double> speeds;
  std::ranges::transform(distances, std::back_inserter(points), [&](double distance) { return path_.sample(distance); });
  std::ranges::transform(points, std::back_inserter(speeds), [&](const PathPoint& point) {
    return curvature_limited_speed(point, params_at(point));
  });
  // The rest at the end of an open path is that of the profile, on any ground.
  const double end_of_path = path_.is_closed() ? std::numeric_limits<double>::infinity() : path_.length() - 2.0 * spacing;
  for (std::size_t i = 0; i < samples; ++i) {
    const bool holds_profile = not raised or i == samples - 1 or distances[i] > end_of_path;
    if (holds_profile) { speeds[i] = std::min(speeds[i], speed_at(distances[i])); }
  }
  for (std::size_t i = samples - 1; i-- > 0;) {
    speeds[i] = std::min(speeds[i], brakeable_speed(params_at(points[i]), points[i], speeds[i + 1], spacing));
  }
  allow_for_drive_swing(params, points, speeds, spacing, false);
  return { .speeds = std::move(speeds), .raised = raised };
}

}// namespace control
