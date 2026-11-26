#pragma once

#include <optional>
#include <vector>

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

// Desired state at each MPC step k = 0..N. When track_position is false, only heading and speed are regulated.
struct ReferenceTrajectory
{
  std::vector<ReferencePoint> points;
  bool track_position{ true };
};

struct HeadingSpeedCommand
{
  double heading{};
  double speed{};
};

auto make_heading_reference(const VehicleState& state, const HeadingSpeedCommand& command, int steps, double dt)
  -> ReferenceTrajectory;

// A path through waypoints together with the speed profile used to traverse it.
class Course
{
public:
  // Consecutive duplicate waypoints are merged; waypoints() returns the distinct ones in travel order.
  Course(const std::vector<Waypoint>& waypoints, bool closed, const SpeedProfileParams& profile);

  void set_speed_profile(const SpeedProfileParams& profile);

  [[nodiscard]] auto path() const -> const Path& { return path_; }
  [[nodiscard]] auto waypoints() const -> const std::vector<Waypoint>& { return waypoints_; }
  [[nodiscard]] auto waypoint_distances() const -> const std::vector<double>& { return waypoint_distances_; }
  [[nodiscard]] auto speeds() const -> const std::vector<double>& { return speeds_; }
  [[nodiscard]] auto profile() const -> const SpeedProfileParams& { return profile_; }
  [[nodiscard]] auto speed_at(double distance) const -> double;

  // Reference that starts at `start_distance` and advances along the path at the profiled speed. Given the measured
  // speed, the reference speed instead starts there and ramps toward the profile at the available acceleration, so
  // it is always reachable (and never invites a detour that would gain speed faster).
  [[nodiscard]] auto reference_from(double start_distance,
    int steps,
    double dt,
    std::optional<double> measured_speed = std::nullopt) const -> ReferenceTrajectory;

private:
  Path path_;
  std::vector<Waypoint> waypoints_;
  std::vector<double> waypoint_distances_;
  std::vector<double> speeds_;
  SpeedProfileParams profile_;
};

}// namespace control
