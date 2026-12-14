#pragma once

#include <cstddef>
#include <limits>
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
};

struct WaypointMissionParams
{
  double tolerance{ 1.0 };// [m] a waypoint passed within this distance is achieved
  // [m] Each update searches for the progress only this far from the last progress.
  double projection_window{ 5.0 };
  // [m/s] The last waypoint of an open course is reached within `tolerance` of it and slower than this speed.
  double stopped_speed{ 0.2 };
  // [m] At the start, the mission skips the waypoints more than this distance behind the progress of the vehicle.
  double pass_margin{ 0.5 };
};

// Tracks progress along a course. For each waypoint passed, it records the closest approach.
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

}// namespace control
