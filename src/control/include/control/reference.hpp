#pragma once

#include <functional>
#include <optional>
#include <vector>

#include "control/dubins.hpp"
#include "control/found_ground.hpp"
#include "control/ground_estimate.hpp"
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

// What the controller regulates: the full map-frame pose, only heading and speed (manual driving), or a hold of the
// vehicle at rest. For a hold, the controller applies the brakes.
enum class TrackingMode { heading_speed, position, hold };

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

// What the vehicle can do now, as measured and learned on board. A reference stays within it.
struct VehicleCondition
{
  std::optional<double> measured_speed{};
  double speed_scale{ 1.0 };// fraction of the profiled speed to use (see recovery_speed_scale)
  std::optional<double> learned_grip{};// [m/s²] the grip that the controller felt the ground give
  // What the vehicle sensed or learned of the ground ahead. The plan goes by it in the place of the ground of its map.
  std::optional<FoundGround> found_ground{};
  // [m] Along the path: the vehicle must be at rest here, for example short of lethal ground. The plan brakes to rest
  // before it within the planned braking. A vehicle too fast for that gets a reference that brakes harder.
  std::optional<double> stop_at{};
};

// How hard a stop brakes. Both kinds stay within the grip that the vehicle learned.
// - comfortable: within the comfort deceleration of the profile, the brake margin and the grip margin of the plan.
// - urgent: within all of the brakes and the drive grip margin of the grip. With no map of the ground, the brakes are
//   not known, and an urgent stop slows at the comfort deceleration.
// On a descent that the brakes cannot hold, a stop gains speed as gravity forces it.
enum class StopKind { comfortable, urgent };

// Reference that stops the vehicle on `heading` from the measured position, as a stop of `kind` within `profile`
// brakes. It starts at the measured speed of `condition`.
auto make_heading_stop_reference(const VehicleState& state,
  double heading,
  const SpeedProfileParams& profile,
  const VehicleCondition& condition,
  StopKind kind,
  int steps,
  double dt) -> ReferenceTrajectory;

// Reference that drives a heading command toward a stop: it comes to rest `stop_at` [m] (of `condition`) ahead of the
// measured position on the commanded heading, within the planned braking of `profile` and the learned grip.
auto make_heading_approach_reference(const VehicleState& state,
  const HeadingSpeedCommand& command,
  const SpeedProfileParams& profile,
  const VehicleCondition& condition,
  int steps,
  double dt) -> ReferenceTrajectory;

// The fastest speed, up to `most`, from which the planned braking brings the vehicle to rest within `distance` [m] on
// `heading`.
auto stoppable_speed(const VehicleState& state,
  double heading,
  const SpeedProfileParams& profile,
  std::optional<double> learned_grip,
  double distance,
  double most) -> double;

// Reference that holds a vehicle at rest: zero speed at the measured position, on `yaw`. The controller holds it with
// the brakes (TrackingMode::hold).
auto make_hold_reference(const VehicleState& state, double yaw, int steps) -> ReferenceTrajectory;

// What the vehicle learned of the ground where it is, from its own measurements:
// - grip: the grip that the controller felt the ground give [m/s²], when it learned one,
// - resistance: the deceleration beyond the road load of the map that the controller felt [m/s²], as mud gives.
struct LearnedGround
{
  std::optional<double> grip{};
  double resistance{ 0.0 };
};

// The learned ground of an estimate. A deceleration lower than the model gives zero resistance: the plan does not use
// ground that is easier than its map.
auto learned_ground(const GroundEstimate& estimate) -> LearnedGround;

// The profile on the ground that the vehicle learned. A profile without a ground capability stays as it is.
auto within_learned(SpeedProfileParams profile, const LearnedGround& learned) -> SpeedProfileParams;

// The limit of a route that joins two others: the lower one, where a route has one.
auto narrower(std::optional<double> first, std::optional<double> second) -> std::optional<double>;

// A path through waypoints and the speed profile for it.
class Course
{
public:
  // Consecutive duplicate waypoints merge into one. waypoints() returns the distinct waypoints in travel order.
  // The path is the one that the vehicle drives through the waypoints, with no turn tighter than
  // profile.min_turning_radius (see Path::within_turning_radius).
  Course(const std::vector<Waypoint>& waypoints, PathClosure closure, const SpeedProfileParams& profile);

  // A course without waypoints along an open path, which the vehicle leaves at `end_speed` [m/s] at most. For a stretch
  // of a longer way.
  static auto along(Path path, const SpeedProfileParams& profile, double end_speed) -> Course;

  // A new min_turning_radius gives a new path through the same waypoints.
  void set_speed_profile(const SpeedProfileParams& profile);

  // [m] The most that a vehicle can go to each side of the path, on cheaper ground (see ShiftParams::most_offset), when
  // the route sets less than the vehicle allows. Empty: the vehicle alone sets it.
  void set_most_offset(std::optional<double> most_offset) { most_offset_ = most_offset; }
  [[nodiscard]] auto most_offset() const -> std::optional<double> { return most_offset_; }

  [[nodiscard]] auto path() const -> const Path& { return path_; }
  [[nodiscard]] auto waypoints() const -> const std::vector<Waypoint>& { return waypoints_; }
  [[nodiscard]] auto waypoint_distances() const -> const std::vector<double>& { return waypoint_distances_; }
  [[nodiscard]] auto speeds() const -> const std::vector<double>& { return speeds_; }
  [[nodiscard]] auto profile() const -> const SpeedProfileParams& { return profile_; }
  [[nodiscard]] auto speed_at(double distance) const -> double;

  // Reference that starts at `start_distance` and moves along the path at the profiled speed.
  // - With a measured speed, the reference speed starts at that speed. It then increases toward the profile at the
  //   available acceleration: within the drive grip margin of the grip (the learned grip, when there is one) that the
  //   cornering and the pull of a side slope leave. Thus the vehicle can always reach it, and it need not turn off the
  //   path to free grip for the drive.
  // - The speed scale multiplies the profiled speed before the ramp. Thus the ramp also climbs from rest to a lowered
  //   target.
  // - With a learned grip, the profile ahead is replanned within that grip: corners and braking for them stay within
  //   the grip. A vehicle that did not feel the ground yet thus brakes early and gently.
  // - With found ground, the profile ahead is replanned on it, within the learned grip. Worse ground than that of the map
  //   lowers the profile, and better ground raises it.
  [[nodiscard]] auto reference_from(double start_distance, int steps, double dt, const VehicleCondition& condition = {}) const
    -> ReferenceTrajectory;

  // Reference for a vehicle that is off its path. It follows the shortest forward path, with no turn tighter than
  // `turning_radius`, from the vehicle pose to the course a short distance after `start_distance` (the projection of
  // the vehicle). Then it continues along the course. A vehicle that faces away from its path cannot reach the nearest
  // point of the path by driving forward. The rejoining path gives it a reachable reference. Speeds follow
  // reference_from, and the rejoining turns limit them.
  [[nodiscard]] auto rejoining_reference(const Pose& pose,
    double start_distance,
    double turning_radius,
    int steps,
    double dt,
    const VehicleCondition& condition = {}) const -> ReferenceTrajectory;

  // Reference that stops the vehicle along the path from `start_distance`, as a stop of `kind` brakes (see StopKind).
  // It starts at the measured speed of `condition`, and it never asks for more speed than reference_from plans.
  [[nodiscard]] auto stopping_reference(double start_distance,
    int steps,
    double dt,
    const VehicleCondition& condition,
    StopKind kind) const -> ReferenceTrajectory;

  // Whether a vehicle at `start_distance`, at the measured speed of `condition`, comes to rest at its `stop_at` with
  // the planned braking.
  [[nodiscard]] auto stops_in_time(double start_distance, const VehicleCondition& condition) const -> bool;

  // The first impasse on the rest of the course for a vehicle at rest at `start_distance` (see find_impasse), on the
  // ground that the vehicle learned: the ground of the map, within the learned grip, with the learned resistance added
  // to its road load. Empty when the course is traversable or the ground is not known.
  [[nodiscard]] auto impasse_from(double start_distance, const LearnedGround& learned) const -> std::optional<Impasse>;

private:
  Course(Path path, const SpeedProfileParams& profile, double end_speed);

  // The fastest speed at each distance from which the planned braking brings the vehicle to rest at `stop_at` (see
  // VehicleCondition::stop_at).
  [[nodiscard]] auto stop_envelope(double start_distance, double stop_at, const SpeedProfileParams& params) const
    -> std::vector<double>;
  // The planned speed at each distance along the path, for a reference that starts at `start_distance`.
  [[nodiscard]] auto planned_speed_from(double start_distance, const VehicleCondition& condition) const
    -> std::function<double(double)>;

  // The distance after `start_distance` that the vehicle can need to stop from cruise, with the braking that `params`
  // allow.
  [[nodiscard]] auto stopping_distance(const SpeedProfileParams& params, double start_distance) const -> double;
  struct Replan
  {
    std::vector<double> speeds;
    // Whether the vehicle found better ground than that of the map. The speeds can then be faster than the profile.
    bool raised{ false };
  };
  // Whether the vehicle found clearly better ground at `distance` [m] along the path than its map has there.
  [[nodiscard]] auto is_better_at(double distance, const GroundCapability& on_found_ground) const -> bool;
  // Whether the profile at `distance` [m] still gains speed from a place where the vehicle found better ground. The
  // profile is then too slow there also when the ground at `distance` is as on the map.
  [[nodiscard]] auto gains_speed_from_better(double distance, const GroundCapability& on_found_ground) const -> bool;
  // Profiled speeds at the samples of the path from `first_sample`, far enough ahead to stop from cruise, replanned
  // for `condition`. The speed scale does not apply here: on a descent that the brakes cannot hold, a scaled speed is
  // lower than gravity takes the vehicle, and the braking pass would then stop the vehicle before that descent for
  // good. The caller caps the result at the scaled profile.
  // The last sample has the speed of the profile, because the replan does not know what comes after it.
  [[nodiscard]] auto speeds_for(double first_sample, const VehicleCondition& condition) const -> Replan;

  Path path_;
  std::vector<Waypoint> waypoints_;
  std::vector<double> waypoint_distances_;
  std::vector<double> speeds_;
  SpeedProfileParams profile_;
  std::optional<double> most_offset_;
};

}// namespace control
