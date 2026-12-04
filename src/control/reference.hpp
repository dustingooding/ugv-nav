#pragma once

#include <functional>
#include <optional>
#include <vector>

#include "control/dubins.hpp"
#include "control/path.hpp"
#include "control/speed_profile.hpp"
#include "control/vehicle_state.hpp"

namespace control {

struct ReferencePoint
{
  double x{};
  double y{};
  double yaw{};
  double speed{};
  double curvature{};
};

// What the controller regulates: the full map-frame pose, or only heading and speed (manual driving).
enum class TrackingMode { heading_speed, position };

// Desired state at each MPC step k = 0..N.
struct ReferenceTrajectory
{
  std::vector<ReferencePoint> points;
  TrackingMode tracking{ TrackingMode::position };
};

struct HeadingSpeedCommand
{
  double heading{};
  double speed{};
};

auto make_heading_reference(const VehicleState& state, const HeadingSpeedCommand& command, int steps, double dt)
  -> ReferenceTrajectory;

// What the vehicle can do now, as measured and learned on board, for a reference to stay within.
struct VehicleCondition
{
  std::optional<double> measured_speed{};
  double speed_scale{ 1.0 };// fraction of the profiled speed to aim for (see recovery_speed_scale)
  std::optional<double> learned_grip{};// [m/s²] the grip the controller has felt the ground give
};

// A path through waypoints together with the speed profile used to traverse it.
class Course
{
public:
  // Consecutive duplicate waypoints are merged; waypoints() returns the distinct ones in travel order.
  Course(const std::vector<Waypoint>& waypoints, PathClosure closure, const SpeedProfileParams& profile);

  void set_speed_profile(const SpeedProfileParams& profile);

  [[nodiscard]] auto path() const -> const Path& { return path_; }
  [[nodiscard]] auto waypoints() const -> const std::vector<Waypoint>& { return waypoints_; }
  [[nodiscard]] auto waypoint_distances() const -> const std::vector<double>& { return waypoint_distances_; }
  [[nodiscard]] auto speeds() const -> const std::vector<double>& { return speeds_; }
  [[nodiscard]] auto profile() const -> const SpeedProfileParams& { return profile_; }
  [[nodiscard]] auto speed_at(double distance) const -> double;

  // Reference that starts at `start_distance` and advances along the path at the profiled speed. Given the measured
  // speed, the reference speed instead starts there and ramps toward the profile at the available acceleration, so
  // it is always reachable (and never invites a detour that would gain speed faster). The speed scale scales the
  // profiled speed before the ramp, so a lowered target is still one the ramp climbs to from rest. Given the grip the
  // vehicle has learned, the profile ahead is replanned within it: corners no faster, and braking for them no
  // harder, than that grip allows, so a vehicle that has not yet felt the ground brakes early and gently.
  [[nodiscard]] auto reference_from(double start_distance, int steps, double dt, const VehicleCondition& condition = {}) const
    -> ReferenceTrajectory;

  // Reference for a vehicle off its path: the shortest path forwards that turns no tighter than `turning_radius` from
  // the vehicle's pose to the course a little ahead of `start_distance` (its projection there), then on along the
  // course. Heading for the nearest point of the path instead can only lead a vehicle facing away from it further off,
  // and stall it where standing still costs least. Speeds are planned as for reference_from, and no faster than the
  // rejoining turns allow.
  [[nodiscard]] auto rejoining_reference(const Pose& pose,
    double start_distance,
    double turning_radius,
    int steps,
    double dt,
    const VehicleCondition& condition = {}) const -> ReferenceTrajectory;

private:
  // The speed planned at each distance along the path for a reference starting at `start_distance`.
  [[nodiscard]] auto planned_speed_from(double start_distance, const VehicleCondition& condition) const
    -> std::function<double(double)>;

  // How far ahead of `start_distance` the vehicle could need to stop from cruise, braking as `params` allow.
  [[nodiscard]] auto stopping_distance(const SpeedProfileParams& params, double start_distance) const -> double;
  // Profiled speeds from `start_distance` far enough ahead to stop from cruise, replanned within `grip`.
  [[nodiscard]] auto speeds_within_grip(double start_distance, double speed_scale, double grip) const
    -> std::vector<double>;

  Path path_;
  std::vector<Waypoint> waypoints_;
  std::vector<double> waypoint_distances_;
  std::vector<double> speeds_;
  SpeedProfileParams profile_;
};

}// namespace control
