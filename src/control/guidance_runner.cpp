#include "control/guidance_runner.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <numbers>
#include <span>
#include <stdexcept>
#include <utility>

#include "control/angles.hpp"
#include "control/ground_in_frame.hpp"
#include "control/heading_walk.hpp"
#include "control/travel_frame.hpp"

namespace control {

namespace {
  // [m] How far ahead a vehicle at `speed` looks for what it must stop short of.
  auto look_ahead_distance(const GuidanceParams& params, double speed) -> double
  {
    return params.least_look_ahead + 0.5 * speed * speed / params.look_ahead_braking;
  }

  auto impasse_kind(costmap::ZoneKind kind) -> ImpasseKind
  {
    return kind == costmap::ZoneKind::keep_out ? ImpasseKind::keep_out : ImpasseKind::keep_in;
  }
}// namespace

auto mission_params(const GuidanceParams& params) -> WaypointMissionParams
{
  return WaypointMissionParams{ .tolerance = params.waypoint_tolerance,
    .projection_window = params.projection_window,
    .stopped_speed = params.stopped_speed,
    .pass_margin = params.pass_margin };
}

void GuidanceRunner::command_heading_speed(const HeadingSpeedCommand& command)
{
  command_ = command;
  leaving_zone_.reset();
  wait_at_.reset();
  shifts_.reset();
  status_.mode = GuidanceMode::heading_speed;
}

void GuidanceRunner::clear_command()
{
  if (last_measured_ and std::abs(last_measured_->speed) >= params_.stopped_speed) {
    throw std::logic_error("stop the vehicle before you clear its route");
  }
  if (route()) { log_passed_waypoints(); }
  command_ = std::monostate{};
  log_.start_course({});
  leaving_zone_.reset();
  wait_at_.reset();
  shifts_.reset();
  status_.mode = GuidanceMode::waypoints;
  status_.blocked.reset();
  status_.held_short = false;
  restart_reports();
}

void GuidanceRunner::set_gear(Gear gear)
{
  stop_latch_.request(gear);
  report_stop_latch();
  if (stop_latch_.gear() != gear) {
    throw std::logic_error("the emergency stop is latched: release it before Drive");
  }
}

void GuidanceRunner::emergency_stop(EmergencyStopCause cause)
{
  stop_latch_.engage(cause);
  report_stop_latch();
}

void GuidanceRunner::release_emergency_stop()
{
  stop_latch_.release();
  report_stop_latch();
}

void GuidanceRunner::report_solve(double measured_at, bool usable)
{
  stop_latch_.report_solve(measured_at, usable, params_.solver_failure_time);
  report_stop_latch();
}

// Takes the gear and the emergency stop into the status. A change of the gear starts the motion state again.
void GuidanceRunner::report_stop_latch()
{
  status_.emergency_stopped = stop_latch_.is_latched();
  status_.emergency_stop_cause = stop_latch_.cause();
  if (stop_latch_.gear() == status_.gear) { return; }
  status_.gear = stop_latch_.gear();
  status_.parked = false;
  status_.motion = Driving{};
  parked_since_.reset();
  recovery_.reset();
}

void GuidanceRunner::follow_waypoints(const std::vector<Waypoint>& waypoints,
  PathClosure closure,
  const SpeedProfileParams& profile)
{
  const int route = status_.route + 1;
  build_course(route_points(waypoints, route), closure, in_travel(profile), std::nullopt, route);
  body_profile_ = profile;
}

void GuidanceRunner::follow_course(Course course)
{
  if (course.profile() != profile_) { course.set_speed_profile(profile_); }
  const int route = status_.route + 1;
  auto origins = origins_on(course, route_points(course.waypoints(), route));
  start_course(std::move(course), std::move(origins), route);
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
  build_course(append_points(waypoints, route), PathClosure::open, profile_, most_offset_left(), route);
}

auto GuidanceRunner::waypoints_after_append(const std::vector<Waypoint>& waypoints) const -> std::vector<Waypoint>
{
  std::vector<Waypoint> course_waypoints;
  std::ranges::transform(
    append_points(waypoints, status_.route + 1), std::back_inserter(course_waypoints), &RoutePoint::waypoint);
  return course_waypoints;
}

void GuidanceRunner::append_course(Course course, const std::vector<Waypoint>& waypoints)
{
  const int route = status_.route + 1;
  const auto points = append_points(waypoints, route);
  auto origins = origins_left_on(course, points);
  course.set_most_offset(narrower(course.most_offset(), most_offset_left()));
  if (not origins) {
    build_course(points, PathClosure::open, profile_, course.most_offset(), route);
    return;
  }
  if (course.profile() != profile_) { course.set_speed_profile(profile_); }
  start_course(std::move(course), std::move(*origins), route);
}

// The points of the course that an append of `waypoints` as `route` follows: the vehicle's position, the waypoints of
// the route not yet passed with the shape of their legs, then the new waypoints.
auto GuidanceRunner::append_points(const std::vector<Waypoint>& waypoints, int route) const -> std::vector<RoutePoint>
{
  if (mission() and mission()->course().path().is_closed()) {
    throw std::invalid_argument("a closed route takes no appended waypoints");
  }
  std::vector<RoutePoint> points;
  if (mission() and not mission()->completed()) {
    const auto& course_waypoints = mission()->course().waypoints();
    const auto& origins = log_.origins();
    for (std::size_t index = mission()->next_waypoint(); index < course_waypoints.size(); ++index) {
      std::ranges::move(shape_of_leg(index), std::back_inserter(points));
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

// Points on the leg of the course that ends at waypoint `index`, from the vehicle when it is on that leg. With them, a
// course that takes more waypoints keeps the curve of this leg: a spline alone bends it towards the new waypoints.
// A leg with searched waypoints has such points already.
auto GuidanceRunner::shape_of_leg(std::size_t index) const -> std::vector<RoutePoint>
{
  const auto& course = mission()->course();
  const auto& waypoints = course.waypoints();
  const auto is_searched = [&](std::size_t at) { return waypoints[at].kind == WaypointKind::searched; };
  if (index == 0 or is_searched(index - 1) or is_searched(index)) { return {}; }
  constexpr double most_pieces = 10.0;
  const double end = course.waypoint_distances()[index];
  const double begin = std::max(course.waypoint_distances()[index - 1], mission()->progress());
  const double least_piece = std::max(1.0, profile_.turning_radius);
  const double piece = std::max(least_piece, (end - begin) / most_pieces);
  std::vector<RoutePoint> shape;
  const auto add = [&](double distance) {
    const auto point = course.path().sample(distance);
    shape.push_back({ .waypoint = { .x = point.x, .y = point.y, .kind = WaypointKind::searched }, .origin = {} });
  };
  double left = end - begin;
  for (; left >= 2.0 * piece; left -= piece) { add(end - left + piece); }
  // The turn to the new waypoints starts on the last piece of the course, so that piece is short.
  const bool last_leg = index + 1 == waypoints.size();
  for (; last_leg and left >= 4.0 * least_piece; left /= 2.0) { add(end - left / 2.0); }
  return shape;
}

void GuidanceRunner::build_course(const std::vector<RoutePoint>& points,
  PathClosure closure,
  const SpeedProfileParams& profile,
  std::optional<double> most_offset,
  int route)
{
  std::vector<Waypoint> waypoints;
  std::ranges::transform(points, std::back_inserter(waypoints), &RoutePoint::waypoint);
  Course course{ waypoints, closure, profile };
  course.set_most_offset(most_offset);
  auto origins = origins_on(course, points);
  start_course(std::move(course), std::move(origins), route);
}

auto GuidanceRunner::most_offset_left() const -> std::optional<double>
{
  return mission() and not mission()->completed() ? mission()->course().most_offset() : std::nullopt;
}

auto GuidanceRunner::corridor_of(const Course& course) const -> double
{
  const auto& shift = params_.shift;
  return shift.enabled ? std::min(shift.most_offset, course.most_offset().value_or(shift.most_offset)) : 0.0;
}

auto GuidanceRunner::place_on_route(double distance) const -> PathPoint
{
  return followed_course().path().sample(as_followed(ahead_on_course(distance)));
}

auto GuidanceRunner::RoutePoint::is_at(const Waypoint& place) const -> bool
{
  constexpr double same_position = 1e-6;// [m]
  return std::hypot(waypoint.x - place.x, waypoint.y - place.y) <= same_position;
}

// Each waypoint of the course takes the origin of the route point at its position. The course merges consecutive
// duplicates into the first of them, and keeps the positions of the points within rounding.
auto GuidanceRunner::origins_on(const Course& course, const std::vector<RoutePoint>& points) -> Origins
{
  Origins origins;
  auto point = points.begin();
  for (const auto& waypoint : course.waypoints()) {
    while (point != points.end() and not point->is_at(waypoint)) { ++point; }
    origins.push_back(point != points.end() ? point->origin : std::nullopt);
    if (point != points.end()) { ++point; }
  }
  return origins;
}

// The origins on a ready course that ends with `points`, the ones that are left to drive. The waypoints before them have
// none: the vehicle passed them. Empty when the course does not fit: it does not go through each point that is a
// waypoint of a route, or the vehicle is not between the passed waypoints and the ones that are left.
auto GuidanceRunner::origins_left_on(const Course& course, const std::vector<RoutePoint>& points) const
  -> std::optional<Origins>
{
  const auto& waypoints = course.waypoints();
  Origins origins(waypoints.size());
  auto left = points.size();
  auto first_left = waypoints.size();
  while (first_left > 0 and left > 0 and points[left - 1].is_at(waypoints[first_left - 1])) {
    --first_left;
    // The course merges consecutive duplicates into the first of them.
    while (left > 0 and points[left - 1].is_at(waypoints[first_left])) { origins[first_left] = points[--left].origin; }
  }
  const auto unmatched = std::span{ points }.first(left);
  const bool misses_waypoint =
    std::ranges::any_of(unmatched, [](const RoutePoint& point) { return point.origin.has_value(); });
  if (misses_waypoint or not is_between(course, first_left)) { return std::nullopt; }
  return origins;
}

// Whether the vehicle is on `course`, past the waypoints before `first_left` and not past the others.
auto GuidanceRunner::is_between(const Course& course, std::size_t first_left) const -> bool
{
  if (not last_measured_) { return true; }
  const auto& vehicle = *last_measured_;
  const auto mission = mission_params(params_);
  const double progress = course.path().project_along(vehicle.x, vehicle.y, vehicle.yaw, mission.start_slack);
  const auto nearest = course.path().sample(progress);
  if (std::hypot(nearest.x - vehicle.x, nearest.y - vehicle.y) > mission.tolerance) { return false; }
  const auto& distances = course.waypoint_distances();
  // A vehicle at rest within the tolerance of the last waypoint of a route passed it.
  const double passed_margin = std::max(mission.tolerance, mission.pass_margin);
  for (std::size_t index = 0; index < distances.size(); ++index) {
    const bool passed = index < first_left;
    // A point that only shapes a leg is no waypoint to pass.
    if (passed and course.waypoints()[index].kind == WaypointKind::searched) { continue; }
    if (passed and distances[index] > progress + passed_margin) { return false; }
    if (not passed and distances[index] < progress - mission.pass_margin) { return false; }
  }
  return true;
}

void GuidanceRunner::start_course(Course course, Origins origins, int route)
{
  if (this->route()) { log_passed_waypoints(); }
  profile_ = course.profile();
  status_.route = route;
  command_.emplace<WaypointMission>(std::move(course), mission_params(params_));
  log_.start_course(std::move(origins));
  status_.mode = GuidanceMode::waypoints;
  zones_.check_course(mission()->course().path());
  leaving_zone_.reset();
  wait_at_.reset();
  shifts_.reset();
  restart_reports();
}

void GuidanceRunner::log_passed_waypoints()
{
  if (log_.record(mission()->history())) { status_.waypoint_log = log_.entries(); }
}

void GuidanceRunner::reset()
{
  if (route()) {
    // Copy the course first: emplace destroys the current mission and its course before it constructs the new one.
    auto course = route()->course();
    command_.emplace<WaypointMission>(std::move(course), mission_params(params_));
  }
  auto origins = log_.origins();
  log_ = WaypointLog{};
  log_.start_course(std::move(origins));
  status_.waypoint_log.clear();
  leaving_zone_.reset();
  wait_at_.reset();
  shifts_.reset();
  restart_reports();
  restart_estimate();
}

void GuidanceRunner::set_params(const GuidanceParams& params)
{
  if (params.impasse != params_.impasse) { impasse_ = ImpasseMonitor{ params.impasse }; }
  if (recovery_params(params) != recovery_params(params_)) { recovery_ = RecoveryGovernor{ recovery_params(params) }; }
  if (route()) { route()->set_params(mission_params(params)); }
  params_ = params;
  shifts_.set_params(params.shift);
}

auto GuidanceRunner::in_travel(const SpeedProfileParams& profile) const -> SpeedProfileParams
{
  return direction_ == TravelDirection::reverse ? mirrored(profile) : profile;
}

void GuidanceRunner::set_speed_profile(const SpeedProfileParams& profile)
{
  body_profile_ = profile;
  profile_ = in_travel(profile);
  if (not route()) { return; }
  route()->set_speed_profile(profile_);
  shifts_.refresh();
  zones_.check_course(mission()->course().path());
}

void GuidanceRunner::set_travel_direction(TravelDirection direction)
{
  if (direction == direction_) { return; }
  direction_ = direction;
  zones_.turn_footprint();
  set_speed_profile(body_profile_);
  if (last_measured_) { last_measured_ = in_travel_frame(*last_measured_); }
  // The hold keeps the vehicle where it points.
  if (auto* hold = std::get_if<Holding>(&status_.motion)) { hold->yaw = wrap_angle(hold->yaw + std::numbers::pi); }
  recovery_.reset();
}

void GuidanceRunner::set_zones(std::vector<costmap::Zone> zones, costmap::Footprint footprint)
{
  if (direction_ == TravelDirection::reverse) { footprint = mirrored(footprint); }
  if (not zones_.set_zones(std::move(zones), std::move(footprint))) { return; }
  if (route()) { zones_.check_course(mission()->course().path()); }
  shifts_.refresh();
  if (leaving_zone_) { leaving_zone_ = false; }
}

// What the local map holds of the ground that the vehicle sensed or learned, for the plans of this cycle.
auto GuidanceRunner::found_ground() const -> std::optional<FoundGround>
{
  if (not local_ground_) { return std::nullopt; }
  return FoundGround{ .ground = local_ground_,
    .from_map = odom_to_map_.inverse(),
    .better_share = params_.better_ground_share,
    .better_learned_share = params_.better_learned_share,
    .worse_share = params_.worse_ground_share };
}

auto GuidanceRunner::profile_on_found_ground() const -> SpeedProfileParams
{
  auto profile = profile_;
  if (profile.ground) { profile.ground->found_ground = found_ground(); }
  return profile;
}

auto GuidanceRunner::update(const GuidanceObservation& observation, int steps, double dt) -> ReferenceTrajectory
{
  last_measured_ = observation.estimate.state;
  odom_to_map_ = observation.estimate.odom_to_map;
  last_grip_ = observation.ground.grip;
  status_.blocked.reset();
  status_.held_short = false;
  status_.urgent_stop = false;
  stop_at_.reset();
  block_at_.reset();
  stop_margin_ = params_.lethal_margin + 2.0 * observation.estimate.position_standard_deviation();
  heading_aligned_ = heading_aligned_ or observation.estimate.status.heading == EstimateStatus::aligned;
  position_lost_ = is_position_lost(position_lost_,
    observation.estimate.status.position,
    observation.estimate.position_standard_deviation(),
    { .slowing = params_.slowing_position_deviation, .most = params_.most_position_deviation });
  slow_on_backup(observation.estimate);
  watch_for_breach(observation.estimate.state);
  if (route()) {
    route()->update(observation.estimate.state, observation.estimate.valid_at);
    choose_shift(observation);
    report_progress();
    watch_for_arrival(observation);
  }
  track_from(observation);
  if (status_.gear == Gear::park) { watch_for_parked(observation); }

  const auto& measured = observation.estimate.state;
  const bool at_rest = std::abs(measured.speed) < params_.stopped_speed;
  auto stops = standing_stops(observation.estimate);
  DrivePlan plan;
  if (stops.empty()) {
    plan = plan_drive(observation);
    if (plan.stop) { stops.push_back(*plan.stop); }
  } else {
    recovery_.reset();
    const auto cause = resolve_stops(stops)->cause;
    const bool looks_ahead = cause == StopCause::park or cause == StopCause::position_lost;
    if (looks_ahead and not at_rest and not std::holds_alternative<Holding>(status_.motion)) {
      if (const auto ahead = park_stop_ahead(observation)) { stops.push_back(*ahead); }
    }
  }
  status_.motion = next_motion(status_.motion,
    resolve_stops(stops),
    { .yaw = measured.yaw,
      .at_rest = at_rest,
      .position = plan.position,
      .place_tolerance = params_.waypoint_tolerance });
  report_motion();
  auto reference = reference_for(plan, observation, steps, dt);
  if (route()) { watch_for_impasse(observation, reference); }
  return reference;
}

void GuidanceRunner::track_from(const GuidanceObservation& observation)
{
  tracked_ = observation.estimate.state;
  if (route()) { tracked_progress_ = followed_progress(); }
  if (observation.smooth_offset.is_zero()) { return; }
  tracked_ = observation.smooth_offset.applied_to(tracked_);
  if (not route()) { return; }
  const double window = params_.projection_window + observation.smooth_offset.position.norm();
  const auto& path = followed_course().path();
  const double shift = path.project(tracked_.x, tracked_.y, tracked_progress_, window) - tracked_progress_;
  tracked_progress_ += path.is_closed() ? std::remainder(shift, path.length()) : shift;
}

void GuidanceRunner::choose_shift(const GuidanceObservation& observation)
{
  if (not params_.shift.enabled and not shifts_.followed()) { return; }
  const auto& measured = observation.estimate.state;
  const auto& course = mission()->course();
  center_local_costmap(measured);
  const double cruise = course.profile().cruise_speed;
  constexpr double horizon = 10.0;// [s] longer than the horizon of a controller and the interval between two choices
  const auto nearest = followed_course().path().sample(followed_progress());
  const bool is_on_followed =
    std::hypot(measured.x - nearest.x, measured.y - nearest.y) <= params_.cross_track_deadband
    and not facing_away_from_path(measured, nearest);
  shifts_.update({ .course = course,
    .progress = mission()->progress(),
    .time = observation.estimate.valid_at,
    .speed = measured.speed,
    .may_change = is_on_followed and status_.gear == Gear::drive and not status_.emergency_stopped and not position_lost_
                  and not leaving_zone_.value_or(false),
    .local_costmap = local_costmap_.get(),
    .heading_surcharge = &heading_surcharge_,
    .map_to_odom = odom_to_map_.inverse(),
    .zones = zones_,
    .zone_margin = params_.lethal_margin,
    .found_ground = found_ground(),
    .learned_grip = observation.ground.grip,
    .reach = cruise * horizon + look_ahead_distance(params_, cruise) });
  if (const auto* beside = shifts_.followed()) {
    const double expected = beside->path.driven_distance(shifts_.unwrapped_progress());
    beside_progress_ = beside->path.path().project(measured.x, measured.y, expected, params_.projection_window);
  }
}

auto GuidanceRunner::followed_course() const -> const Course&
{
  const auto* beside = shifts_.followed();
  return beside ? beside->course : mission()->course();
}

auto GuidanceRunner::followed_progress() const -> double
{
  return shifts_.followed() ? beside_progress_ : mission()->progress();
}

// A distance along the designated course, as mission()->progress() counts it, along the followed one.
auto GuidanceRunner::as_followed(double designated) const -> double
{
  const auto* beside = shifts_.followed();
  if (not beside) { return designated; }
  const double ahead = designated - mission()->progress();
  const double unwrapped = shifts_.unwrapped_progress() + ahead;
  const double end = beside->path.designated_distance(beside->path.path().length());
  return beside->path.driven_distance(unwrapped) + std::max(0.0, unwrapped - end);
}

auto GuidanceRunner::as_designated(double followed) const -> double
{
  const auto* beside = shifts_.followed();
  if (not beside) { return followed; }
  return beside->path.designated_distance(followed) - shifts_.unwrapped_progress() + mission()->progress();
}

// The stop requests that need no look ahead of the vehicle. With one of them, the vehicle does not follow its command.
auto GuidanceRunner::standing_stops(const StateEstimate& estimate) const -> std::vector<StopRequest>
{
  const auto& measured = estimate.state;
  const auto way = stop_way(measured);
  std::vector<StopRequest> stops;
  if (status_.emergency_stopped) {
    stops.push_back({ .cause = StopCause::emergency, .kind = StopKind::urgent, .way = way });
  }
  if (must_stop_in_zone(measured)) {
    stops.push_back({ .cause = StopCause::zone_breach, .kind = StopKind::urgent, .way = way });
  }
  if (status_.gear == Gear::park) { stops.push_back({ .cause = StopCause::park, .way = way }); }
  if (position_lost_) { stops.push_back({ .cause = StopCause::position_lost, .way = way }); }
  if (route() and status_.arrived) { stops.push_back({ .cause = StopCause::arrival, .way = way }); }
  if (not has_command()) { stops.push_back({ .cause = StopCause::no_command, .way = way }); }
  return stops;
}

// [m/s] The most of `speed` that the vehicle drives at with this estimate.
// - Until the estimator aligns the heading for the first time, the vehicle crawls. The movement shows the heading.
// - On an estimate of the backup, it slows to backup_speed_share of the speed (see slow_on_backup).
// - In dead reckoning, it slows from the slowing deviation of the position to a third at the most deviation.
auto GuidanceRunner::careful_speed(const StateEstimate& estimate, double speed) const -> double
{
  if (not heading_aligned_) { speed = std::min(speed, params_.crawl_speed); }
  if (slowing_on_backup_) {
    speed = std::max(params_.backup_speed_share * speed, speed - slowing_on_backup_->reduction);
  }
  if (estimate.status.position != EstimateStatus::dead_reckoning) { return speed; }
  constexpr double least_share = 1.0 / 3.0;
  const double range = std::max(1e-6, params_.most_position_deviation - params_.slowing_position_deviation);
  const double excess = (estimate.position_standard_deviation() - params_.slowing_position_deviation) / range;
  return speed * (1.0 - (1.0 - least_share) * std::clamp(excess, 0.0, 1.0));
}

// Takes speed off while the estimate comes from the backup. The brakes give most_braking at most, with what they need to
// hold the speed on a descent: ice carries that. So a vehicle on a steep descent keeps its speed until the slope eases.
void GuidanceRunner::slow_on_backup(const StateEstimate& estimate)
{
  if (not estimate.from_backup) {
    slowing_on_backup_.reset();
    return;
  }
  if (not slowing_on_backup_) { slowing_on_backup_ = SlowingOnBackup{ .updated_at = estimate.valid_at }; }
  constexpr double most_braking{ 0.5 };// [m/s²]
  const double grade = estimate.slope ? estimate.slope->along(estimate.state.yaw) : 0.0;
  const double holds_speed = standard_gravity * std::max(0.0, -grade);
  auto& [reduction, updated_at] = *slowing_on_backup_;
  reduction += std::max(0.0, most_braking - holds_speed) * std::max(0.0, estimate.valid_at - updated_at);
  updated_at = estimate.valid_at;
}

void GuidanceRunner::report_motion()
{
  const auto* hold = std::get_if<Holding>(&status_.motion);
  status_.held_short = hold and hold->cause == StopCause::planned_stop;
  const auto* stopping = std::get_if<Stopping>(&status_.motion);
  status_.urgent_stop =
    stopping and stopping->stop.kind == StopKind::urgent and stopping->stop.cause != StopCause::emergency;
}

auto GuidanceRunner::reference_for(const DrivePlan& plan,
  const GuidanceObservation& observation,
  int steps,
  double dt) const -> ReferenceTrajectory
{
  if (const auto* hold = std::get_if<Holding>(&status_.motion)) {
    return make_hold_reference(tracked_, hold->yaw, steps);
  }
  if (const auto* stopping = std::get_if<Stopping>(&status_.motion)) {
    // The vehicle follows its command to a planned stop, unless it must stop on the heading that it has.
    const auto& stop = stopping->stop;
    const bool follows_command = stop.cause == StopCause::planned_stop and stop.way != StopWay::own_heading;
    if (not follows_command) { return stop_reference(stop, plan.speed_scale, observation, steps, dt); }
  }
  if (plan.heading) { return heading_reference(plan, observation, steps, dt); }
  return course_reference(plan, observation, steps, dt);
}

auto GuidanceRunner::plan_drive(const GuidanceObservation& observation) -> DrivePlan
{
  if (route()) { return plan_course(observation); }
  recovery_.reset();
  auto command = std::get<HeadingSpeedCommand>(command_);
  command.speed = careful_speed(observation.estimate, command.speed);
  return plan_heading(observation, command);
}

// A command that the vehicle takes while it is in a zone may drive it out, until it is out once.
void GuidanceRunner::watch_for_breach(const VehicleState& measured)
{
  status_.zone_breach = zones_.breach(measured);
  if (not leaving_zone_ or not status_.zone_breach) {
    leaving_zone_ = status_.zone_breach.has_value();
  }
}

// [m] The radius of a turn at `speed` within the comfort limit and the learned grip. Zero at rest for a vehicle that
// pivots.
auto GuidanceRunner::turn_radius(double speed, const std::optional<double>& grip) const -> double
{
  const double cornering = std::min(profile_.max_lateral_acceleration, grip.value_or(profile_.max_lateral_acceleration));
  const bool pivots = profile_.min_turning_radius <= 0.0;
  return std::max(pivots ? 0.0 : profile_.turning_radius, speed * speed / cornering);
}

// In a zone, a vehicle that its command does not drive out must stop. An operator nudges the vehicle out with a heading
// command from a stop, so a vehicle that is still fast stops first.
auto GuidanceRunner::must_stop_in_zone(const VehicleState& measured) const -> bool
{
  if (not status_.zone_breach) { return false; }
  constexpr double nudge_overspeed = 0.5;// [m/s]
  const bool too_fast_to_nudge = not route() and std::abs(measured.speed) > params_.nudge_speed + nudge_overspeed;
  return not leaving_zone_.value_or(false) or too_fast_to_nudge;
}

// The plan of a heading command, or of a vehicle that goes back to its course near a zone.
// - The vehicle stops the stop margin short of a zone or lethal ground on the turn onto the heading or on the heading,
//   and holds there until the command leads clear of it.
// - A vehicle on slick ground can fail to make the turn. So it goes no faster than it can stop short of a zone or lethal
//   ground on the heading that it has. A vehicle that pivots also keeps the room to turn in place short of a zone, until
//   it is on the heading. Any other goes at a crawl at least, because it must roll to turn.
// - In a zone, the command drives the vehicle out at nudge_speed at most. The vehicle holds when the command does not
//   lead out.
auto GuidanceRunner::plan_heading(const GuidanceObservation& observation, HeadingSpeedCommand command) -> DrivePlan
{
  const auto& measured = observation.estimate.state;
  const auto& grip = observation.ground.grip;
  const auto profile = profile_on_found_ground();
  center_local_costmap(measured);
  constexpr double exit_reach = 200.0;// [m] how far a command may lead before it is out of a zone
  const double reach = look_ahead_distance(params_, std::max(std::abs(measured.speed), command.speed));
  const double reaction_distance = std::abs(measured.speed) * params_.brake_reaction_time;
  const bool pivots = profile_.min_turning_radius <= 0.0;
  const double least_speed = pivots ? 0.0 : params_.crawl_speed;
  const double radius = turn_radius(measured.speed, grip);

  const bool leaving = status_.zone_breach.has_value();
  if (leaving) {
    command.speed = std::min(command.speed, params_.nudge_speed);
  } else if (const auto ahead = straight_ahead(measured, reach)) {
    const double distance = ahead->distance - stop_margin_ - reaction_distance;
    const double stoppable = stoppable_speed(measured, measured.yaw, profile, grip, distance, command.speed);
    command.speed = std::min(command.speed, std::max(least_speed, stoppable));
  }
  constexpr double turned = std::numbers::pi / 36.0;// 5°
  if (pivots and not leaving and std::abs(std::remainder(command.heading - measured.yaw, 2.0 * std::numbers::pi)) > turned) {
    if (const auto room = zones_.room_to_pivot(measured, measured.yaw, reach)) {
      const double distance = *room - reaction_distance;
      command.speed = stoppable_speed(measured, measured.yaw, profile, grip, distance, command.speed);
    }
  }
  const auto block =
    block_on_heading(measured, command.heading, radius, leaving ? std::max(reach, exit_reach) : reach, leaving);
  if (not block) { return { .heading = command }; }
  status_.blocked = block;
  const double stop_at = std::max(0.0, block->distance - stop_margin_);
  const bool at_stop = std::abs(measured.speed) < params_.stopped_speed and stop_at <= params_.waypoint_tolerance;
  if (not at_stop
      and measured.speed > stoppable_speed(measured, command.heading, profile, grip, block->distance, measured.speed)) {
    return { .heading = command,
      .stop = StopRequest{ .cause = StopCause::near_block, .kind = StopKind::urgent, .way = StopWay::own_heading } };
  }
  // To turn, a vehicle rolls on. So one that must stop now stops on the heading that it has.
  const bool stops_now = stop_at <= reaction_distance + params_.waypoint_tolerance;
  return { .heading = command,
    .stop = StopRequest{ .cause = StopCause::planned_stop,
      .way = stops_now ? StopWay::own_heading : StopWay::commanded_heading,
      .place = stop_at } };
}

auto GuidanceRunner::heading_reference(const DrivePlan& plan,
  const GuidanceObservation& observation,
  int steps,
  double dt) const -> ReferenceTrajectory
{
  if (not plan.stop) { return make_heading_reference(tracked_, *plan.heading, steps, dt); }
  const double reaction_distance = std::abs(tracked_.speed) * params_.brake_reaction_time;
  const VehicleCondition condition{ .measured_speed = tracked_.speed,
    .learned_grip = observation.ground.grip,
    .found_ground = found_ground(),
    .stop_at = *plan.stop->place - reaction_distance };
  return make_heading_approach_reference(tracked_, *plan.heading, profile_on_found_ground(), condition, steps, dt);
}

void GuidanceRunner::watch_for_parked(const GuidanceObservation& observation)
{
  if (std::abs(observation.estimate.state.speed) >= params_.stopped_speed) {
    parked_since_.reset();
    status_.parked = false;
    return;
  }
  if (not parked_since_) { parked_since_ = observation.estimate.valid_at; }
  status_.parked = observation.estimate.valid_at - *parked_since_ >= params_.arrival_dwell - 1e-9;
}

// What a moving vehicle in Park must stop short of. The stop in Park is comfortable, but it brakes at least as hard as
// a zone or lethal ground ahead needs.
// - Along its path, it keeps the stop margin to the block ahead, as the plan in Drive does. When the block itself is
//   nearer than the planned braking, the stop is urgent.
// - Off the path and on a heading command, the stop is urgent when the planned braking does not keep the margin.
auto GuidanceRunner::park_stop_ahead(const GuidanceObservation& observation) -> std::optional<StopRequest>
{
  const auto& measured = observation.estimate.state;
  if (not follows_path(measured)) {
    if (leaving_zone_.value_or(false) or not must_brake_hard_off_course(observation)) { return std::nullopt; }
    return StopRequest{ .cause = StopCause::near_block, .kind = StopKind::urgent, .way = StopWay::own_heading };
  }
  const auto block = block_on_course(measured);
  if (not block) { return std::nullopt; }
  const double start = followed_progress();
  const VehicleCondition at_block{ .measured_speed = measured.speed,
    .learned_grip = observation.ground.grip,
    .found_ground = found_ground(),
    .stop_at = block->distance };
  if (not followed_course().stops_in_time(start, at_block)) {
    return StopRequest{ .cause = StopCause::near_block, .kind = StopKind::urgent, .way = StopWay::course };
  }
  return StopRequest{ .cause = StopCause::planned_stop,
    .way = StopWay::course,
    .place = std::max(start, block->distance - stop_margin_) };
}

// Whether a vehicle that does not follow a path needs more than the planned braking to keep lethal_margin to the first
// zone or lethal ground on the heading that it has, or on its turn onto the commanded heading.
auto GuidanceRunner::must_brake_hard_off_course(const GuidanceObservation& observation) -> bool
{
  const auto& measured = observation.estimate.state;
  const auto& grip = observation.ground.grip;
  const auto profile = profile_on_found_ground();
  const auto needs_more = [&](double heading, double distance) {
    const double stop_at = distance - params_.lethal_margin;
    return measured.speed > stoppable_speed(measured, heading, profile, grip, stop_at, measured.speed);
  };
  center_local_costmap(measured);
  const double reach = look_ahead_distance(params_, measured.speed);
  const auto ahead = straight_ahead(measured, reach);
  if (ahead and needs_more(measured.yaw, ahead->distance)) { return true; }
  const auto* command = std::get_if<HeadingSpeedCommand>(&command_);
  if (not command) { return false; }
  const double heading = command->heading;
  const auto on_turn = block_on_heading(measured, heading, turn_radius(measured.speed, grip), reach, false);
  return on_turn and needs_more(heading, on_turn->distance);
}

// Where a stop goes that is for no block ahead. On a route it follows the path. A vehicle that is beside its path or
// faces away from it stops on the heading that it has: the controller would speed up to reach a stop on the path. A
// vehicle on a heading command stops on the commanded heading.
auto GuidanceRunner::stop_way(const VehicleState& measured) const -> StopWay
{
  if (std::holds_alternative<HeadingSpeedCommand>(command_)) { return StopWay::commanded_heading; }
  return follows_path(measured) ? StopWay::course : StopWay::own_heading;
}

auto GuidanceRunner::stop_reference(const StopRequest& stop,
  double speed_scale,
  const GuidanceObservation& observation,
  int steps,
  double dt) const -> ReferenceTrajectory
{
  VehicleCondition condition{ .measured_speed = tracked_.speed,
    .speed_scale = speed_scale,
    .learned_grip = observation.ground.grip,
    .found_ground = found_ground() };
  if (stop.way == StopWay::course) {
    condition.stop_at = tracked_place(stop.place);
    return followed_course().stopping_reference(tracked_progress_, steps, dt, condition, stop.kind);
  }
  const double heading = stop.way == StopWay::commanded_heading ? heading_command().heading : tracked_.yaw;
  return make_heading_stop_reference(tracked_, heading, profile_on_found_ground(), condition, stop.kind, steps, dt);
}

auto GuidanceRunner::heading_command() const -> HeadingSpeedCommand
{
  const auto* command = std::get_if<HeadingSpeedCommand>(&command_);
  return command ? *command : HeadingSpeedCommand{};
}

// Whether a stop can follow the path: the vehicle is on a route, not beside its path, and does not face away from it.
auto GuidanceRunner::follows_path(const VehicleState& measured) const -> bool
{
  if (not route()) { return false; }
  const auto nearest = followed_course().path().sample(followed_progress());
  const bool beside_path =
    std::hypot(measured.x - nearest.x, measured.y - nearest.y) > params_.cross_track_deadband;
  return not beside_path and not facing_away_from_path(measured, nearest);
}

void GuidanceRunner::report_progress()
{
  status_.progress = mission()->progress();
  status_.traveled = mission()->traveled();
  const auto* beside = shifts_.followed();
  status_.shift = beside ? beside->shift.at(shifts_.unwrapped_progress()).offset : 0.0;
  status_.lateral_error = mission()->lateral_error() - status_.shift;
  status_.next_waypoint = mission()->next_waypoint();
  status_.laps = mission()->laps();
  log_passed_waypoints();
}

void GuidanceRunner::watch_for_arrival(const GuidanceObservation& observation)
{
  const auto& path = mission()->course().path();
  if (path.is_closed()) { return; }
  constexpr double end_margin = 1e-3;// [m]
  status_.path_end_reached = status_.path_end_reached or mission()->progress() >= path.length() - end_margin;

  const auto& measured = observation.estimate.state;
  const auto& end = mission()->course().waypoints().back();
  const bool stopped_at_end = std::hypot(measured.x - end.x, measured.y - end.y) <= params_.waypoint_tolerance
                              and std::abs(measured.speed) < params_.stopped_speed;
  if (not stopped_at_end) {
    stopped_since_.reset();
    return;
  }
  if (not stopped_since_) { stopped_since_ = observation.estimate.valid_at; }
  status_.arrived = status_.arrived or observation.estimate.valid_at - *stopped_since_ >= params_.arrival_dwell - 1e-9;
}

// The plan of a vehicle on a route: along its course, short of what blocks it, or back to the course.
auto GuidanceRunner::plan_course(const GuidanceObservation& observation) -> DrivePlan
{
  const auto& measured = observation.estimate.state;
  const auto& course = followed_course();
  const double start = followed_progress();
  watch_course_ahead(measured);
  DrivePlan plan{ .position = start };
  if (stop_at_) {
    plan.stop = StopRequest{ .cause = StopCause::planned_stop, .way = StopWay::course, .place = stop_at_ };
  }
  if (held_short_of_block(measured)) {
    recovery_.reset();
    return plan;
  }
  const auto tracked_nearest = course.path().sample(tracked_progress_);
  plan.speed_scale = recovery_.govern(std::hypot(tracked_.x - tracked_nearest.x, tracked_.y - tracked_nearest.y));
  if (auto way_back = way_back_to_course(observation, course.path().sample(start))) {
    if (way_back->instead) { return *way_back->instead; }
    plan.speed_scale = std::min(plan.speed_scale, way_back->speed / profile_.cruise_speed);
  }
  const double careful = careful_speed(observation.estimate, profile_.cruise_speed);
  if (careful < profile_.cruise_speed) {
    plan.speed_scale = std::min(plan.speed_scale, careful / profile_.cruise_speed);
  }
  const bool rejoins = course.profile().turning_radius > 0.0 and facing_away_from_path(tracked_, tracked_nearest);
  if (stop_at_ and not rejoins and std::abs(measured.speed) >= params_.stopped_speed) {
    // The planned stop has the stop margin to spare. When the block itself is nearer than the planned braking, the
    // vehicle brakes as hard as it can.
    const VehicleCondition at_block{ .measured_speed = measured.speed,
      .speed_scale = plan.speed_scale,
      .learned_grip = observation.ground.grip,
      .found_ground = found_ground(),
      .stop_at = std::min(*stop_at_ + stop_margin_, block_at_.value_or(std::numeric_limits<double>::infinity())) };
    if (not course.stops_in_time(start, at_block)) {
      plan.stop = StopRequest{ .cause = StopCause::near_block, .kind = StopKind::urgent, .way = StopWay::course };
    }
  }
  return plan;
}

// A place on the course as the tracked progress counts it: as far ahead of the smooth position as it is of the vehicle.
auto GuidanceRunner::tracked_place(const std::optional<double>& place) const -> std::optional<double>
{
  const double shift = tracked_progress_ - followed_progress();
  if (not place or shift == 0.0) { return place; }
  return *place + shift;
}

auto GuidanceRunner::course_reference(const DrivePlan& plan,
  const GuidanceObservation& observation,
  int steps,
  double dt) const -> ReferenceTrajectory
{
  const auto& course = followed_course();
  const double start = tracked_progress_;
  const VehicleCondition condition{ .measured_speed = tracked_.speed,
    .speed_scale = plan.speed_scale,
    .learned_grip = observation.ground.grip,
    .found_ground = found_ground(),
    .stop_at = tracked_place(plan.stop ? plan.stop->place : std::nullopt) };
  const double turning_radius = course.profile().turning_radius;
  if (turning_radius > 0.0 and facing_away_from_path(tracked_, course.path().sample(start))) {
    return course.rejoining_reference(
      { .x = tracked_.x, .y = tracked_.y, .yaw = tracked_.yaw }, start, turning_radius, steps, dt, condition);
  }
  return course.reference_from(start, steps, dt, condition);
}

auto GuidanceRunner::way_back_to_course(const GuidanceObservation& observation, const PathPoint& nearest)
  -> std::optional<WayBack>
{
  const auto& measured = observation.estimate.state;
  const auto& grip = observation.ground.grip;
  constexpr double small_turn = std::numbers::pi / 12.0;// 15°
  const double cross_track = std::hypot(measured.x - nearest.x, measured.y - nearest.y);
  const double turn = std::abs(std::remainder(measured.yaw - nearest.yaw, 2.0 * std::numbers::pi));
  const bool on_course = cross_track <= 0.5 * params_.lethal_margin and turn <= small_turn;
  if (on_course or leaving_zone_.value_or(false)) { return std::nullopt; }
  const auto ahead = straight_ahead(measured, look_ahead_distance(params_, measured.speed));
  if (not ahead) { return std::nullopt; }

  const auto profile = profile_on_found_ground();
  const auto stoppable_within = [&](double distance) {
    return stoppable_speed(measured, measured.yaw, profile, grip, distance, profile_.cruise_speed);
  };
  const double reaction_distance = std::abs(measured.speed) * params_.brake_reaction_time;
  WayBack way_back{ .speed = stoppable_within(ahead->distance - stop_margin_ - reaction_distance), .instead = {} };
  if (way_back.speed >= params_.crawl_speed and measured.speed <= stoppable_within(ahead->distance)) {
    return way_back;
  }

  recovery_.reset();
  if (ahead->kind != ImpasseKind::lethal_ground) {
    // Near a zone, the vehicle goes back as an operator would command it: toward the course, at a crawl. It aims at the
    // course ahead, or at the nearest point of the course when a zone is in the way.
    constexpr double join_distance = 2.0;// [m] along the course, past the nearest point
    const auto join = followed_course().path().sample(followed_progress() + join_distance + cross_track);
    const auto toward = [&](const PathPoint& point) { return std::atan2(point.y - measured.y, point.x - measured.x); };
    const double radius = profile_.min_turning_radius <= 0.0 ? 0.0 : profile_.turning_radius;
    const double way = radius * std::numbers::pi + cross_track;// [m] the longest turn and the distance to the course
    const bool ahead_is_clear = not zones_.on_heading(measured, toward(join), radius, way, false);
    const double bearing = ahead_is_clear or cross_track < join_distance ? toward(join) : toward(nearest);
    way_back.instead = plan_heading(observation, { .heading = bearing, .speed = params_.crawl_speed });
    return way_back;
  }

  status_.blocked = ahead;
  const bool moves = std::abs(measured.speed) >= params_.stopped_speed;
  const bool urgent = moves and measured.speed > stoppable_within(ahead->distance);
  way_back.instead = DrivePlan{ .stop = StopRequest{ .cause = urgent ? StopCause::near_block : StopCause::planned_stop,
                                  .kind = urgent ? StopKind::urgent : StopKind::comfortable,
                                  .way = StopWay::own_heading } };
  return way_back;
}

// The first zone or lethal ground on the heading that the vehicle has, within `reach` [m].
auto GuidanceRunner::straight_ahead(const VehicleState& measured, double reach) const -> std::optional<Impasse>
{
  return block_on_heading(measured, measured.yaw, 0.0, reach, false);
}

// The first zone or lethal ground within `reach` [m] for a vehicle that turns onto `heading` at `radius` [m] and then
// drives straight on. A vehicle that is `leaving` a zone may drive out of it (see ZoneGuard::on_heading), but not over
// lethal ground.
auto GuidanceRunner::block_on_heading(const VehicleState& measured, double heading, double radius, double reach, bool leaving) const
  -> std::optional<Impasse>
{
  std::optional<Impasse> first;
  if (const auto zone = zones_.on_heading(measured, heading, radius, reach, leaving)) {
    first = Impasse{ .distance = zone->distance, .grade = 0.0, .kind = impasse_kind(zone->kind) };
    reach = zone->distance;
  }
  if (const auto lethal = lethal_ground_on_heading(measured, heading, radius, reach)) {
    first = Impasse{ .distance = *lethal, .grade = 0.0, .kind = ImpasseKind::lethal_ground };
  }
  return first;
}

// [m] Where the outline first covers lethal ground on the local costmap, on the way of block_on_heading. The search ends
// where the vehicle leaves the map. No planner checked the way of a vehicle without a route, so there each cell that
// the map calls lethal counts, whatever its confidence. On a route, the cell must be known well enough to be lethal.
auto GuidanceRunner::lethal_ground_on_heading(const VehicleState& measured, double heading, double radius, double reach) const
  -> std::optional<double>
{
  if (not local_costmap_) { return std::nullopt; }
  const auto on_map = [&](const costmap::Pose& pose) { return local_costmap_->geometry().cell_at(pose.x, pose.y); };
  const auto blocks = [&](const costmap::Pose& pose) {
    if (not route()) { return local_costmap_->called_lethal(pose); }
    return local_costmap_->footprint_cost(pose).value >= costmap::lethal;
  };
  const auto map_to_odom = odom_to_map_.inverse();
  HeadingWalk walk{ { .x = measured.x, .y = measured.y, .yaw = measured.yaw }, heading, radius };
  for (; walk.distance() < reach; walk.advance()) {
    const auto pose = transformed(walk.pose(), map_to_odom);
    if (not on_map(pose)) { break; }
    if (blocks(pose)) { return walk.distance(); }
  }
  return std::nullopt;
}

void GuidanceRunner::center_local_costmap(const VehicleState& measured)
{
  if (not local_costmap_) { return; }
  const costmap::Point place{ .x = measured.x, .y = measured.y };
  (void)local_costmap_->recenter(transformed(place, odom_to_map_.inverse()));
}

// The first of the lethal ground on the local costmap and the zone on the course ahead blocks the course: the plan stops
// the stop margin short of it. A vehicle that waits for a new route stops at its waiting place, if that is nearer.
void GuidanceRunner::watch_course_ahead(const VehicleState& measured)
{
  if (wait_at_) { stop_at_ = as_followed(ahead_on_course(*wait_at_)); }
  auto block = block_on_course(measured);
  if (not block) { return; }
  const double short_of_block = std::max(followed_progress(), block->distance - stop_margin_);
  block_at_ = block->distance;
  stop_at_ = std::min(short_of_block, stop_at_.value_or(short_of_block));
  block->distance = mission()->course().path().normalize_distance(as_designated(block->distance));
  status_.blocked = block;
}

// The first of the lethal ground on the local costmap and the zone on the course ahead. Its distance is along the
// path, not wrapped.
auto GuidanceRunner::block_on_course(const VehicleState& measured) -> std::optional<Impasse>
{
  const auto lethal = lethal_ground_ahead(measured);
  const auto* beside = shifts_.followed();
  const auto zone = (beside ? beside->zones : zones_).on_course(followed_progress(), leaving_zone_.value_or(false));
  if (not lethal and not zone) { return std::nullopt; }
  const bool zone_first = zone and (not lethal or zone->distance <= *lethal);
  return Impasse{ .distance = zone_first ? zone->distance : *lethal,
    .grade = 0.0,
    .kind = zone_first ? impasse_kind(zone->kind) : ImpasseKind::lethal_ground };
}

// `distance` as the mission counts its progress: on a closed course, the next time that the vehicle comes there. A place
// that the vehicle has just passed is where it is.
auto GuidanceRunner::ahead_on_course(double distance) const -> double
{
  const auto& path = mission()->course().path();
  const double progress = mission()->progress();
  if (not path.is_closed()) { return std::max(distance, progress); }
  const double ahead = std::fmod(std::fmod(distance - progress, path.length()) + path.length(), path.length());
  return ahead > 0.5 * path.length() ? progress : progress + ahead;
}

auto GuidanceRunner::waiting_place() const -> std::optional<WaitingPlace>
{
  if (not route() or not last_measured_) { return std::nullopt; }
  const auto& measured = *last_measured_;
  const auto on_body = [&](const VehicleState& state) {
    return direction_ == TravelDirection::reverse ? in_body_frame(state) : state;
  };
  const auto& course = followed_course();
  const double progress = followed_progress();
  const auto nearest = course.path().sample(progress);
  const bool off_course =
    std::hypot(measured.x - nearest.x, measured.y - nearest.y) > params_.cross_track_deadband;
  if (std::abs(measured.speed) < params_.stopped_speed or off_course) {
    return WaitingPlace{ .distance = mission()->progress(), .vehicle = on_body(measured) };
  }
  constexpr double step = 0.5;// [m]
  const double end = std::min(stop_at_.value_or(progress + course.path().length()), progress + course.path().length());
  VehicleCondition condition{ .measured_speed = measured.speed,
    .learned_grip = last_grip_,
    .found_ground = found_ground(),
    .stop_at = progress };
  while (*condition.stop_at < end and not course.stops_in_time(progress, condition)) { *condition.stop_at += step; }
  const double distance = std::min(end, *condition.stop_at + measured.speed * params_.brake_reaction_time);
  const auto place = course.path().sample(distance);
  return WaitingPlace{ .distance = as_designated(distance),
    .vehicle = on_body({ .x = place.x, .y = place.y, .yaw = place.yaw, .speed = 0.0 }) };
}

// Moves the local costmap to the vehicle and checks the course ahead within it, as far as the outline stays on the map.
// Gives the distance along the path (not wrapped) where the outline first covers lethal ground.
auto GuidanceRunner::lethal_ground_ahead(const VehicleState& measured) -> std::optional<double>
{
  if (not local_costmap_) { return std::nullopt; }
  center_local_costmap(measured);
  const auto& geometry = local_costmap_->geometry();
  const double reach = local_costmap_->footprint().circumscribed_radius();
  const auto on_map = [&](const costmap::Pose& point) {
    return point.x - reach >= geometry.origin_x and point.y - reach >= geometry.origin_y
           and point.x + reach <= geometry.origin_x + geometry.resolution * geometry.columns
           and point.y + reach <= geometry.origin_y + geometry.resolution * geometry.rows;
  };
  const auto& path = followed_course().path();
  const double start = followed_progress();
  const double end = path.is_closed() ? start + path.length() : path.length();
  const double step = 0.5 * geometry.resolution;
  const auto map_to_odom = odom_to_map_.inverse();
  std::vector<costmap::Pose> poses;
  for (double distance = start; distance <= end; distance += step) {
    const auto point = path.sample(distance);
    const auto pose = transformed(costmap::Pose{ .x = point.x, .y = point.y, .yaw = point.yaw }, map_to_odom);
    if (not on_map(pose)) { break; }
    poses.push_back(pose);
  }
  if (poses.empty()) { return std::nullopt; }
  if (const auto* beside = shifts_.followed()) {
    // No planner checked the ground beside the route, so there each cell that the map calls lethal counts.
    for (std::size_t i = 0; i < poses.size(); ++i) {
      const double distance = start + step * static_cast<double>(i);
      const bool off_route = std::abs(beside->shift.at(beside->path.designated_distance(distance)).offset) > 1e-6;
      const bool blocks = off_route ? local_costmap_->called_lethal(poses[i])
                                    : local_costmap_->footprint_cost(poses[i]).value >= costmap::lethal;
      if (blocks) { return distance; }
    }
    return std::nullopt;
  }
  const auto cost = local_costmap_->path_cost(poses);
  return cost.first_lethal.transform([&](double along) { return start + along; });
}

// True when the vehicle is at rest within the waypoint tolerance of its stop short of the block.
auto GuidanceRunner::held_short_of_block(const VehicleState& measured) const -> bool
{
  return stop_at_ and std::abs(measured.speed) < params_.stopped_speed
         and *stop_at_ - followed_progress() <= params_.waypoint_tolerance;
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
  const auto& measured = observation.estimate.state;
  const auto nearest = followed_course().path().sample(followed_progress());
  double asked_speed = 0.0;
  for (const auto& point : reference.points) { asked_speed = std::max(asked_speed, point.speed); }
  const auto& imu = observation.imu;
  const double grade = imu and imu->normal_gravity > 0.0 ? -imu->longitudinal_gravity / imu->normal_gravity : 0.0;
  const auto evidence = impasse_.observe({ .time = observation.estimate.valid_at,
    .traveled = mission()->traveled(),
    .cross_track = std::hypot(measured.x - nearest.x, measured.y - nearest.y),
    .asked_speed = asked_speed,
    .at_speed_floor = recovery_.at_floor(),
    .grade = grade,
    .learned_grip = observation.ground.grip,
    .learned_resistance = std::max(0.0, observation.ground.resistance),
    .route_goes_on = status_.gear == Gear::drive and not status_.zone_breach and not at_route_end(measured) });
  if (evidence) {
    status_.impasse_reports.push_back(
      { .evidence = *evidence, .progress = mission()->progress(), .blocked = status_.blocked });
  }
}

// True at the end of an open route: the progress reached the end of the path, or the vehicle is within the waypoint
// tolerance of the final waypoint.
auto GuidanceRunner::at_route_end(const VehicleState& measured) const -> bool
{
  if (mission()->course().path().is_closed()) { return false; }
  const auto& end = mission()->course().waypoints().back();
  return status_.path_end_reached
         or std::hypot(measured.x - end.x, measured.y - end.y) <= params_.waypoint_tolerance;
}

void GuidanceRunner::restart_reports()
{
  if (status_.gear == Gear::drive) { status_.motion = Driving{}; }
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
