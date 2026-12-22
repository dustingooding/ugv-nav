#pragma once

#include <cstddef>
#include <limits>
#include <optional>
#include <vector>

#include "control/reference.hpp"
#include "control/vehicle_state.hpp"

namespace control {

struct WaypointRecord
{
  std::size_t index{};
  int lap{};
  double closest_approach{};
  double time{};
  bool within_tolerance{};
  WaypointKind kind{ WaypointKind::required };
};

// True when the vehicle passed every required waypoint of `history` within the tolerance. A suggested waypoint does not
// count.
auto mission_passed(const std::vector<WaypointRecord>& history) -> bool;

struct WaypointMissionParams
{
  double tolerance{ 1.0 };// [m] a waypoint passed within this distance is achieved
  // [m] Each update searches for the progress only this far from the last progress.
  double projection_window{ 5.0 };
  // [m] At the start, the progress is on the point that best matches the heading among the points no more than this
  // much farther than the nearest point. On a closed course, a start this near the end of the loop is at its start.
  double start_slack{ 1.0 };
  // [m/s] The last waypoint of an open course is reached within `tolerance` of it and slower than this speed.
  double stopped_speed{ 0.2 };
  // [m] At the start, the mission skips the waypoints more than this distance behind the progress of the vehicle.
  double pass_margin{ 0.5 };
};

// Sides progress along a course. For each waypoint passed, it records the closest approach.
class WaypointMission
{
public:
  WaypointMission(Course course, WaypointMissionParams params);

  void update(const VehicleState& state, double time);
  void set_params(const WaypointMissionParams& params) { params_ = params; }
  void set_speed_profile(const SpeedProfileParams& profile) { course_.set_speed_profile(profile); }

  [[nodiscard]] auto course() const -> const Course& { return course_; }
  [[nodiscard]] auto tolerance() const -> double { return params_.tolerance; }
  [[nodiscard]] auto progress() const -> double { return progress_; }
  // [m] The distance along the path that the vehicle covered since the start, not wrapped on a closed path.
  [[nodiscard]] auto traveled() const -> double { return traveled_; }
  [[nodiscard]] auto lateral_error() const -> double { return lateral_error_; }
  [[nodiscard]] auto next_waypoint() const -> std::size_t { return next_target_ % course_.waypoints().size(); }
  [[nodiscard]] auto completed() const -> bool { return completed_; }
  [[nodiscard]] auto laps() const -> int;
  [[nodiscard]] auto history() const -> const std::vector<WaypointRecord>& { return history_; }

private:
  void initialize(const VehicleState& state);
  void advance_progress(const VehicleState& state);
  void record_passed_waypoints(const VehicleState& state, double time);
  [[nodiscard]] auto target_distance(std::size_t target) const -> double;
  [[nodiscard]] auto is_final_target(std::size_t target) const -> bool;

  Course course_;
  WaypointMissionParams params_;
  bool initialized_{ false };
  bool completed_{ false };
  double progress_{ 0.0 };
  double traveled_{ 0.0 };
  double lateral_error_{ 0.0 };
  std::size_t next_target_{ 0 };
  double closest_to_target_{ std::numeric_limits<double>::infinity() };
  std::vector<WaypointRecord> history_;
};

// Where a waypoint of a course comes from: the route that the operator sent (numbered from 1) and its index there.
struct WaypointOrigin
{
  int route{};
  std::size_t index{};

  auto operator==(const WaypointOrigin&) const -> bool = default;
};

// The record of a waypoint that the vehicle passed, with its origin.
struct LoggedWaypoint
{
  int route{};
  std::size_t index{};
  WaypointRecord record;
};

// The records of the waypoints passed on all courses, in the order that the vehicle passed them. A course can join the
// waypoints of more than one route. Each waypoint of a course has an origin, or none: the position of the vehicle at
// the start of a course is not a waypoint of a route, and the log leaves it out.
class WaypointLog
{
public:
  // A new course, with the origin of each of its waypoints.
  void start_course(std::vector<std::optional<WaypointOrigin>> origins);
  // Logs the records of the course's mission history that are not in the log yet. True when the log changed.
  auto record(const std::vector<WaypointRecord>& history) -> bool;

  [[nodiscard]] auto entries() const -> const std::vector<LoggedWaypoint>& { return entries_; }
  [[nodiscard]] auto origins() const -> const std::vector<std::optional<WaypointOrigin>>& { return origins_; }

private:
  std::vector<std::optional<WaypointOrigin>> origins_;
  std::size_t logged_{ 0 };// records of the course's history that the log took
  std::vector<LoggedWaypoint> entries_;
};

}// namespace control
