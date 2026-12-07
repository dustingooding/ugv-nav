#include "control/waypoint_mission.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace control {

namespace {
  constexpr double stopped_speed = 0.2;
  constexpr double pass_margin = 0.5;
}// namespace

WaypointMission::WaypointMission(Course course, double tolerance, double projection_window)
  : course_{ std::move(course) }, tolerance_{ tolerance }, projection_window_{ projection_window }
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
  progress_ = course_.path().project(state.x, state.y);
  traveled_ = progress_;
  while (target_distance(next_target_) < traveled_ - pass_margin and not is_final_target(next_target_)) { ++next_target_; }
  initialized_ = true;
}

void WaypointMission::advance_progress(const VehicleState& state)
{
  const auto& path = course_.path();
  const double projected = path.project(state.x, state.y, progress_, projection_window_);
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
                          ? (distance <= tolerance_ and state.speed < stopped_speed)
                              or traveled_ >= course_.path().length() - 1e-3
                          : traveled_ >= target_distance(next_target_);
    if (not passed) { return; }

    const auto count = course_.waypoints().size();
    history_.push_back({ .index = next_target_ % count,
      .lap = static_cast<int>(next_target_ / count),
      .closest_approach = closest_to_target_,
      .time = time,
      .within_tolerance = closest_to_target_ <= tolerance_ });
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

}// namespace control
