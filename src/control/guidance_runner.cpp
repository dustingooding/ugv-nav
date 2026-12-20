#include "control/guidance_runner.hpp"

#include <algorithm>
#include <cmath>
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
  heading_command_ = command;
  status_.mode = GuidanceMode::heading_speed;
  mission_.reset();
}

void GuidanceRunner::set_gear(Gear gear)
{
  if (gear == status_.gear) { return; }
  status_.gear = gear;
  status_.parked = false;
  held_yaw_.reset();
  parked_since_.reset();
  recovery_.reset();
}

void GuidanceRunner::follow_waypoints(const std::vector<Waypoint>& waypoints,
  PathClosure closure,
  const SpeedProfileParams& profile)
{
  profile_ = profile;
  mission_.emplace(Course{ waypoints, closure, profile }, mission_params(params_));
  status_.mode = GuidanceMode::waypoints;
  restart_reports();
}

void GuidanceRunner::reset()
{
  if (mission_) {
    // Copy the course first: emplace destroys the current mission and its course before it constructs the new one.
    auto course = mission_->course();
    mission_.emplace(std::move(course), mission_params(params_));
  }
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
  if (status_.mode == GuidanceMode::waypoints and mission_) {
    mission_->update(observation.measured, observation.measured_at);
    report_progress();
    watch_for_arrival(observation);
    auto reference = status_.gear == Gear::park ? park_reference(observation, steps, dt)
                                                : waypoint_reference(observation, steps, dt);
    watch_for_impasse(observation, reference);
    return reference;
  }
  recovery_.reset();
  if (status_.gear == Gear::park) { return park_reference(observation, steps, dt); }
  return make_heading_reference(observation.measured, heading_command_, steps, dt);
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
  if (not held_yaw_ and std::abs(measured.speed) < params_.stopped_speed) { held_yaw_ = measured.yaw; }
  if (held_yaw_) { return make_hold_reference(measured, *held_yaw_, steps); }

  const VehicleCondition condition{ .measured_speed = measured.speed, .learned_grip = observation.learned.grip };
  if (status_.mode == GuidanceMode::waypoints and mission_) {
    const auto& course = mission_->course();
    const double start = mission_->progress();
    if (not facing_away_from_path(measured, course.path().sample(start))) {
      return course.stopping_reference(start, steps, dt, condition, StopKind::comfortable);
    }
    return make_heading_stop_reference(measured, measured.yaw, profile_, condition, StopKind::comfortable, steps, dt);
  }
  return make_heading_stop_reference(
    measured, heading_command_.heading, profile_, condition, StopKind::comfortable, steps, dt);
}

void GuidanceRunner::report_progress()
{
  status_.progress = mission_->progress();
  status_.traveled = mission_->traveled();
  status_.lateral_error = mission_->lateral_error();
  status_.next_waypoint = mission_->next_waypoint();
  status_.laps = mission_->laps();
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
    .learned_grip = observation.learned.grip };
  const double turning_radius = course.profile().turning_radius;
  if (turning_radius > 0.0 and facing_away_from_path(measured, nearest)) {
    return course.rejoining_reference(
      { .x = measured.x, .y = measured.y, .yaw = measured.yaw }, start, turning_radius, steps, dt, condition);
  }
  return course.reference_from(start, steps, dt, condition);
}

// True when the vehicle is past the cross-track deadband and heads away from the nearest point of the path. Then
// forward driving takes the vehicle farther off, and a reference that starts at that point gives it no better choice
// than to stand still.
auto GuidanceRunner::facing_away_from_path(const VehicleState& measured, const PathPoint& nearest) const -> bool
{
  const double to_path_x = nearest.x - measured.x;
  const double to_path_y = nearest.y - measured.y;
  const bool off_path = std::hypot(to_path_x, to_path_y) > params_.cross_track_deadband;
  return off_path and std::cos(measured.yaw) * to_path_x + std::sin(measured.yaw) * to_path_y < 0.0;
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

// The planner's verdict on the rest of the route from the vehicle's progress, within the grip in the evidence.
auto GuidanceRunner::judge_route(const ImpasseEvidence& evidence) const -> ImpasseReport
{
  const auto& course = mission_->course();
  if (not course.profile().ground) { return { .evidence = evidence }; }
  return { .evidence = evidence,
    .route_judged = true,
    .route_impasse = course.impasse_from(
      mission_->progress(), { .grip = evidence.learned_grip, .resistance = evidence.learned_resistance }) };
}

void GuidanceRunner::restart_reports()
{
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
