#include "control/guidance_runner.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <stdexcept>
#include <utility>

namespace control {

auto mission_params(const GuidanceParams& params) -> WaypointMissionParams
{
  return WaypointMissionParams{ .tolerance = params.waypoint_tolerance,
    .projection_window = params.projection_window,
    .stopped_speed = params.stopped_speed,
    .pass_margin = params.pass_margin };
}

void GuidanceRunner::command_heading_speed(const HeadingSpeedCommand& command)
{
  commanded_ = true;
  heading_command_ = command;
  status_.mode = GuidanceMode::heading_speed;
  mission_.reset();
}

void GuidanceRunner::set_gear(Gear gear)
{
  if (status_.emergency_stopped and gear == Gear::drive) {
    throw std::logic_error("the emergency stop is latched: release it before Drive");
  }
  if (gear == status_.gear) { return; }
  status_.gear = gear;
  status_.parked = false;
  held_yaw_.reset();
  parked_since_.reset();
  recovery_.reset();
}

void GuidanceRunner::emergency_stop(EmergencyStopCause cause)
{
  set_gear(Gear::park);
  if (not status_.emergency_stopped) { status_.emergency_stop_cause = cause; }
  status_.emergency_stopped = true;
}

void GuidanceRunner::release_emergency_stop()
{
  status_.emergency_stopped = false;
  status_.emergency_stop_cause.reset();
  failing_since_.reset();
}

void GuidanceRunner::report_solve(double measured_at, bool usable)
{
  if (usable) {
    failing_since_.reset();
    return;
  }
  if (not failing_since_) { failing_since_ = measured_at; }
  if (not status_.emergency_stopped and measured_at - *failing_since_ >= params_.solver_failure_time - 1e-9) {
    emergency_stop(EmergencyStopCause::solver_failures);
  }
}

void GuidanceRunner::follow_waypoints(const std::vector<Waypoint>& waypoints,
  PathClosure closure,
  const SpeedProfileParams& profile)
{
  const int route = status_.route + 1;
  start_course(route_points(waypoints, route), closure, profile, route);
}

// The points of a route, each with its origin: its index among the route's waypoints that route search did not add.
// A searched waypoint has no origin.
auto GuidanceRunner::route_points(const std::vector<Waypoint>& waypoints, int route) -> std::vector<RoutePoint>
{
  std::vector<RoutePoint> points;
  std::size_t index = 0;
  for (const auto& waypoint : waypoints) {
    if (waypoint.kind == WaypointKind::searched) {
      points.push_back({ .waypoint = waypoint, .origin = std::nullopt });
    } else {
      points.push_back({ .waypoint = waypoint, .origin = WaypointOrigin{ .route = route, .index = index++ } });
    }
  }
  return points;
}

void GuidanceRunner::append_waypoints(const std::vector<Waypoint>& waypoints)
{
  const int route = status_.route + 1;
  start_course(append_points(waypoints, route), PathClosure::open, profile_, route);
}

auto GuidanceRunner::append_course(const std::vector<Waypoint>& waypoints) const -> Course
{
  const auto points = append_points(waypoints, status_.route + 1);
  std::vector<Waypoint> course_waypoints;
  std::ranges::transform(points, std::back_inserter(course_waypoints), &RoutePoint::waypoint);
  return Course{ course_waypoints, PathClosure::open, profile_ };
}

// The points of the course that an append of `waypoints` as `route` follows: the vehicle's position, the waypoints of
// the route not yet passed, then the new waypoints.
auto GuidanceRunner::append_points(const std::vector<Waypoint>& waypoints, int route) const -> std::vector<RoutePoint>
{
  if (mission_ and mission_->course().path().is_closed()) {
    throw std::invalid_argument("a closed route takes no appended waypoints");
  }
  std::vector<RoutePoint> points;
  if (mission_ and not mission_->completed()) {
    const auto& course_waypoints = mission_->course().waypoints();
    const auto& origins = log_.origins();
    for (std::size_t index = mission_->next_waypoint(); index < course_waypoints.size(); ++index) {
      points.push_back({ .waypoint = course_waypoints[index], .origin = origins[index] });
    }
  }
  std::ranges::move(route_points(waypoints, route), std::back_inserter(points));
  // The course starts at the vehicle, unless its first waypoint is there already.
  constexpr double start_gap = 1.0;// [m]
  if (last_measured_
      and (points.empty()
           or std::hypot(points.front().waypoint.x - last_measured_->x, points.front().waypoint.y - last_measured_->y)
                > start_gap)) {
    points.insert(points.begin(), { .waypoint = { .x = last_measured_->x, .y = last_measured_->y }, .origin = {} });
  }
  return points;
}

// Each waypoint of the course takes the origin of the route point at its position. The course merges consecutive
// duplicates into the first of them, and keeps the positions of the points within rounding.
void GuidanceRunner::start_course(const std::vector<RoutePoint>& points,
  PathClosure closure,
  const SpeedProfileParams& profile,
  int route)
{
  std::vector<Waypoint> waypoints;
  std::ranges::transform(points, std::back_inserter(waypoints), &RoutePoint::waypoint);
  Course course{ waypoints, closure, profile };
  std::vector<std::optional<WaypointOrigin>> origins;
  constexpr double same_position = 1e-6;// [m]
  const auto at = [&](const RoutePoint& point, const Waypoint& waypoint) {
    return std::hypot(point.waypoint.x - waypoint.x, point.waypoint.y - waypoint.y) <= same_position;
  };
  auto point = points.begin();
  for (const auto& waypoint : course.waypoints()) {
    while (point != points.end() and not at(*point, waypoint)) { ++point; }
    origins.push_back(point != points.end() ? point->origin : std::nullopt);
    if (point != points.end()) { ++point; }
  }

  if (mission_) { log_passed_waypoints(); }
  commanded_ = true;
  profile_ = profile;
  status_.route = route;
  mission_.emplace(std::move(course), mission_params(params_));
  log_.start_course(std::move(origins));
  status_.mode = GuidanceMode::waypoints;
  restart_reports();
}

void GuidanceRunner::log_passed_waypoints()
{
  if (log_.record(mission_->history())) { status_.waypoint_log = log_.entries(); }
}

void GuidanceRunner::reset()
{
  if (mission_) {
    // Copy the course first: emplace destroys the current mission and its course before it constructs the new one.
    auto course = mission_->course();
    mission_.emplace(std::move(course), mission_params(params_));
  }
  auto origins = log_.origins();
  log_ = WaypointLog{};
  log_.start_course(std::move(origins));
  status_.waypoint_log.clear();
  restart_reports();
}

void GuidanceRunner::set_params(const GuidanceParams& params)
{
  if (params.impasse != params_.impasse) { impasse_ = ImpasseMonitor{ params.impasse }; }
  if (recovery_params(params) != recovery_params(params_)) { recovery_ = RecoveryGovernor{ recovery_params(params) }; }
  if (mission_) { mission_->set_params(mission_params(params)); }
  params_ = params;
}

void GuidanceRunner::set_speed_profile(const SpeedProfileParams& profile)
{
  profile_ = profile;
  if (mission_) { mission_->set_speed_profile(profile); }
}

auto GuidanceRunner::update(const GuidanceObservation& observation, int steps, double dt) -> ReferenceTrajectory
{
  last_measured_ = observation.measured;
  if (status_.mode == GuidanceMode::waypoints and mission_) {
    mission_->update(observation.measured, observation.measured_at);
    report_progress();
    watch_for_arrival(observation);
    ReferenceTrajectory reference;
    status_.blocked.reset();
    status_.held_short = false;
    stop_at_.reset();
    if (status_.gear == Gear::park) {
      reference = park_reference(observation, steps, dt);
    } else if (status_.arrived) {
      recovery_.reset();
      reference = hold_reference(observation.measured, steps);
    } else {
      watch_for_lethal_ground(observation.measured);
      if (held_short_of_lethal_ground(observation.measured)) {
        status_.held_short = true;
        recovery_.reset();
        reference = hold_reference(observation.measured, steps);
      } else {
        held_yaw_.reset();
        reference = waypoint_reference(observation, steps, dt);
      }
    }
    watch_for_impasse(observation, reference);
    return reference;
  }
  recovery_.reset();
  if (status_.gear == Gear::park) { return park_reference(observation, steps, dt); }
  if (not commanded_) { return hold_reference(observation.measured, steps); }
  return make_heading_reference(observation.measured, heading_command_, steps, dt);
}

// A hold of the vehicle with the brakes, at the heading where the hold started.
auto GuidanceRunner::hold_reference(const VehicleState& measured, int steps) -> ReferenceTrajectory
{
  if (not held_yaw_) { held_yaw_ = measured.yaw; }
  return make_hold_reference(measured, *held_yaw_, steps);
}

void GuidanceRunner::watch_for_parked(const GuidanceObservation& observation)
{
  if (std::abs(observation.measured.speed) >= params_.stopped_speed) {
    parked_since_.reset();
    status_.parked = false;
    return;
  }
  if (not parked_since_) { parked_since_ = observation.measured_at; }
  status_.parked = observation.measured_at - *parked_since_ >= params_.arrival_dwell - 1e-9;
}

// In Park: a comfortable stop, then a hold at the heading where the vehicle stopped. On a route the stop follows the
// path. A vehicle that faces away from its path, and a vehicle on a heading command, stop on their heading.
auto GuidanceRunner::park_reference(const GuidanceObservation& observation, int steps, double dt)
  -> ReferenceTrajectory
{
  watch_for_parked(observation);
  recovery_.reset();
  const auto& measured = observation.measured;
  if (held_yaw_ or std::abs(measured.speed) < params_.stopped_speed) { return hold_reference(measured, steps); }

  const VehicleCondition condition{ .measured_speed = measured.speed, .learned_grip = observation.learned.grip };
  const auto kind = status_.emergency_stopped ? StopKind::urgent : StopKind::comfortable;
  if (status_.mode == GuidanceMode::waypoints and mission_) {
    const auto& course = mission_->course();
    const double start = mission_->progress();
    if (not facing_away_from_path(measured, course.path().sample(start))) {
      return course.stopping_reference(start, steps, dt, condition, kind);
    }
    return make_heading_stop_reference(measured, measured.yaw, profile_, condition, kind, steps, dt);
  }
  return make_heading_stop_reference(measured, heading_command_.heading, profile_, condition, kind, steps, dt);
}

void GuidanceRunner::report_progress()
{
  status_.progress = mission_->progress();
  status_.traveled = mission_->traveled();
  status_.lateral_error = mission_->lateral_error();
  status_.next_waypoint = mission_->next_waypoint();
  status_.laps = mission_->laps();
  log_passed_waypoints();
}

void GuidanceRunner::watch_for_arrival(const GuidanceObservation& observation)
{
  const auto& path = mission_->course().path();
  if (path.is_closed()) { return; }
  constexpr double end_margin = 1e-3;// [m]
  status_.path_end_reached = status_.path_end_reached or mission_->progress() >= path.length() - end_margin;

  const auto& measured = observation.measured;
  const auto& end = mission_->course().waypoints().back();
  const bool stopped_at_end = std::hypot(measured.x - end.x, measured.y - end.y) <= params_.waypoint_tolerance
                              and std::abs(measured.speed) < params_.stopped_speed;
  if (not stopped_at_end) {
    stopped_since_.reset();
    return;
  }
  if (not stopped_since_) { stopped_since_ = observation.measured_at; }
  status_.arrived = status_.arrived or observation.measured_at - *stopped_since_ >= params_.arrival_dwell - 1e-9;
}

auto GuidanceRunner::waypoint_reference(const GuidanceObservation& observation, int steps, double dt)
  -> ReferenceTrajectory
{
  const auto& measured = observation.measured;
  const auto& course = mission_->course();
  const double start = mission_->progress();
  const auto nearest = course.path().sample(start);
  const VehicleCondition condition{ .measured_speed = measured.speed,
    .speed_scale = recovery_.govern(std::hypot(measured.x - nearest.x, measured.y - nearest.y)),
    .learned_grip = observation.learned.grip,
    .stop_at = stop_at_ };
  const double turning_radius = course.profile().turning_radius;
  if (turning_radius > 0.0 and facing_away_from_path(measured, nearest)) {
    return course.rejoining_reference(
      { .x = measured.x, .y = measured.y, .yaw = measured.yaw }, start, turning_radius, steps, dt, condition);
  }
  return course.reference_from(start, steps, dt, condition);
}

// Moves the local costmap to the vehicle and checks the course ahead within it, as far as the outline stays on the map.
// Where the outline first covers lethal ground, the course is blocked: the plan stops lethal_margin short of it.
void GuidanceRunner::watch_for_lethal_ground(const VehicleState& measured)
{
  if (not local_costmap_) { return; }
  (void)local_costmap_->recenter({ .x = measured.x, .y = measured.y });
  const auto& geometry = local_costmap_->geometry();
  const double reach = local_costmap_->footprint().circumscribed_radius();
  const auto on_map = [&](const PathPoint& point) {
    return point.x - reach >= geometry.origin_x and point.y - reach >= geometry.origin_y
           and point.x + reach <= geometry.origin_x + geometry.resolution * geometry.columns
           and point.y + reach <= geometry.origin_y + geometry.resolution * geometry.rows;
  };
  const auto& path = mission_->course().path();
  const double start = mission_->progress();
  const double end = path.is_closed() ? start + path.length() : path.length();
  const double step = 0.5 * geometry.resolution;
  std::vector<costmap::Pose> poses;
  for (double distance = start; distance <= end; distance += step) {
    const auto point = path.sample(distance);
    if (not on_map(point)) { break; }
    poses.push_back({ .x = point.x, .y = point.y, .yaw = point.yaw });
  }
  if (poses.empty()) { return; }
  const auto cost = local_costmap_->path_cost(poses);
  if (not cost.first_lethal) { return; }
  const double distance = start + *cost.first_lethal;
  status_.blocked =
    Impasse{ .distance = path.normalize_distance(distance), .grade = 0.0, .kind = ImpasseKind::lethal_ground };
  stop_at_ = std::max(start, distance - params_.lethal_margin);
}

// True when the vehicle is at rest within the waypoint tolerance of its stop short of lethal ground.
auto GuidanceRunner::held_short_of_lethal_ground(const VehicleState& measured) const -> bool
{
  return stop_at_ and std::abs(measured.speed) < params_.stopped_speed
         and *stop_at_ - mission_->progress() <= params_.waypoint_tolerance;
}

// True when forward driving takes the vehicle away from the path, and a reference that starts at the nearest point of
// the path gives it no better choice than to stand still:
// - past the cross-track deadband, the vehicle heads away from the nearest point of the path,
// - within the deadband, it heads more than 90 degrees from the direction of the path at that point.
auto GuidanceRunner::facing_away_from_path(const VehicleState& measured, const PathPoint& nearest) const -> bool
{
  const double to_path_x = nearest.x - measured.x;
  const double to_path_y = nearest.y - measured.y;
  const bool off_path = std::hypot(to_path_x, to_path_y) > params_.cross_track_deadband;
  const bool heads_from_path = std::cos(measured.yaw) * to_path_x + std::sin(measured.yaw) * to_path_y < 0.0;
  const bool against_path = std::cos(measured.yaw - nearest.yaw) < 0.0;
  return off_path ? heads_from_path : against_path;
}

// Gives the impasse monitor what the guidance measured in this cycle.
void GuidanceRunner::watch_for_impasse(const GuidanceObservation& observation, const ReferenceTrajectory& reference)
{
  const auto& measured = observation.measured;
  const auto nearest = mission_->course().path().sample(mission_->progress());
  double asked_speed = 0.0;
  for (const auto& point : reference.points) { asked_speed = std::max(asked_speed, point.speed); }
  const auto& imu = observation.imu;
  const double grade = imu and imu->normal_gravity > 0.0 ? -imu->longitudinal_gravity / imu->normal_gravity : 0.0;
  const auto evidence = impasse_.observe({ .time = observation.measured_at,
    .traveled = mission_->traveled(),
    .cross_track = std::hypot(measured.x - nearest.x, measured.y - nearest.y),
    .asked_speed = asked_speed,
    .at_speed_floor = recovery_.at_floor(),
    .grade = grade,
    .learned_grip = observation.learned.grip,
    .learned_resistance = observation.learned.resistance,
    .route_goes_on = status_.gear == Gear::drive and not at_route_end(measured) });
  if (evidence) { status_.impasse_reports.push_back(judge_route(*evidence)); }
}

// True at the end of an open route: the progress reached the end of the path, or the vehicle is within the waypoint
// tolerance of the final waypoint.
auto GuidanceRunner::at_route_end(const VehicleState& measured) const -> bool
{
  if (mission_->course().path().is_closed()) { return false; }
  const auto& end = mission_->course().waypoints().back();
  return status_.path_end_reached
         or std::hypot(measured.x - end.x, measured.y - end.y) <= params_.waypoint_tolerance;
}

// The planner's verdict on the rest of the route from the vehicle's progress: the first of the impasse on the ground
// that the course knows, within the grip in the evidence, and the lethal ground on the local costmap.
auto GuidanceRunner::judge_route(const ImpasseEvidence& evidence) const -> ImpasseReport
{
  const auto& course = mission_->course();
  const bool ground_known = course.profile().ground.has_value();
  if (not ground_known and not status_.blocked) { return { .evidence = evidence }; }
  const double progress = mission_->progress();
  const LearnedGround learned{ .grip = evidence.learned_grip, .resistance = evidence.learned_resistance };
  auto impasse = ground_known ? course.impasse_from(progress, learned) : std::nullopt;
  const auto ahead = [&](const Impasse& item) { return course.path().normalize_distance(item.distance - progress); };
  if (status_.blocked and (not impasse or ahead(*status_.blocked) < ahead(*impasse))) { impasse = status_.blocked; }
  return { .evidence = evidence, .route_judged = true, .route_impasse = impasse };
}

void GuidanceRunner::restart_reports()
{
  if (status_.gear == Gear::drive) { held_yaw_.reset(); }
  status_.path_end_reached = false;
  status_.arrived = false;
  stopped_since_.reset();
  recovery_.reset();
  impasse_.reset();
  status_.impasse_reports.clear();
}

auto GuidanceRunner::recovery_params(const GuidanceParams& params) -> RecoveryGovernorParams
{
  return { .deadband = params.cross_track_deadband,
    .distance = params.recovery_distance,
    .speed_floor = params.recovery_speed_floor };
}

}// namespace control
