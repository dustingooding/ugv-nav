#include "control/waypoint_mission.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace control {

WaypointMission::WaypointMission(Course course, WaypointMissionParams params)
  : course_{ std::move(course) }, params_{ params }
{}

auto WaypointMission::laps() const -> int
{
  if (not course_.path().is_closed()) { return 0; }
  return static_cast<int>(std::floor(traveled_ / course_.path().length()));
}

// On a closed course the targets have no end: target t is waypoint (t mod n) on lap (t / n).
auto WaypointMission::target_distance(std::size_t target) const -> double
{
  const auto count = course_.waypoints().size();
  const auto lap = static_cast<double>(target / count);
  return course_.waypoint_distances()[target % count] + lap * course_.path().length();
}

auto WaypointMission::is_final_target(std::size_t target) const -> bool
{
  return not course_.path().is_closed() and target + 1 == course_.waypoints().size();
}

void WaypointMission::initialize(const VehicleState& state)
{
  const auto& path = course_.path();
  progress_ = path.project_along(state.x, state.y, state.yaw, params_.start_slack);
  traveled_ = progress_;
  if (path.is_closed() and progress_ > path.length() - params_.start_slack) { traveled_ = progress_ - path.length(); }
  while (target_distance(next_target_) < traveled_ - params_.pass_margin and not is_final_target(next_target_)) { ++next_target_; }
  initialized_ = true;
}

void WaypointMission::advance_progress(const VehicleState& state)
{
  const auto& path = course_.path();
  const double projected = path.project(state.x, state.y, progress_, params_.projection_window);
  double delta = projected - progress_;
  if (path.is_closed()) { delta = std::remainder(delta, path.length()); }
  traveled_ += delta;
  progress_ = projected;

  const auto point = path.sample(progress_);
  lateral_error_ = -(state.x - point.x) * std::sin(point.yaw) + (state.y - point.y) * std::cos(point.yaw);
}

void WaypointMission::record_passed_waypoints(const VehicleState& state, double time)
{
  while (not completed_) {
    const auto& waypoint = course_.waypoints()[next_target_ % course_.waypoints().size()];
    const double distance = std::hypot(state.x - waypoint.x, state.y - waypoint.y);
    closest_to_target_ = std::min(closest_to_target_, distance);

    const bool passed = is_final_target(next_target_)
                          ? (distance <= params_.tolerance and std::abs(state.speed) < params_.stopped_speed)
                              or traveled_ >= course_.path().length() - 1e-3
                          : traveled_ >= target_distance(next_target_);
    if (not passed) { return; }

    const auto count = course_.waypoints().size();
    history_.push_back({ .index = next_target_ % count,
      .lap = static_cast<int>(next_target_ / count),
      .closest_approach = closest_to_target_,
      .time = time,
      .within_tolerance = closest_to_target_ <= params_.tolerance,
      .kind = waypoint.kind });
    completed_ = is_final_target(next_target_);
    ++next_target_;
    closest_to_target_ = std::numeric_limits<double>::infinity();
  }
}

void WaypointMission::update(const VehicleState& state, double time)
{
  if (not initialized_) {
    initialize(state);
  } else {
    advance_progress(state);
  }
  record_passed_waypoints(state, time);
}

auto mission_passed(const std::vector<WaypointRecord>& history) -> bool
{
  return std::ranges::all_of(history, [](const WaypointRecord& record) {
    return record.within_tolerance or record.kind != WaypointKind::required;
  });
}

void WaypointLog::start_course(std::vector<std::optional<WaypointOrigin>> origins)
{
  origins_ = std::move(origins);
  logged_ = 0;
}

auto WaypointLog::record(const std::vector<WaypointRecord>& history) -> bool
{
  const bool changed = logged_ < history.size();
  for (; logged_ < history.size(); ++logged_) {
    const auto& record = history[logged_];
    if (record.index >= origins_.size() or not origins_[record.index]) { continue; }
    const auto& origin = *origins_[record.index];
    entries_.push_back({ .route = origin.route, .index = origin.index, .record = record });
  }
  return changed;
}

}// namespace control
