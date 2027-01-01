#pragma once

#include <cstddef>
#include <memory>
#include <optional>
#include <utility>
#include <variant>
#include <vector>

#include "control/drive_command.hpp"
#include "control/emergency_stop.hpp"
#include "control/estimate_monitor.hpp"
#include "control/ground_estimate.hpp"
#include "control/impasse_monitor.hpp"
#include "control/motion_state.hpp"
#include "control/pose_smoother.hpp"
#include "control/recovery_governor.hpp"
#include "control/reference.hpp"
#include "control/shift_planner.hpp"
#include "control/state_estimate.hpp"
#include "control/vehicle_state.hpp"
#include "control/waypoint_mission.hpp"
#include "control/zone_guard.hpp"
#include "costmap/costmap.hpp"

namespace control {

enum class GuidanceMode { heading_speed, waypoints };

// Settings of the guidance. A vehicle profile sets them for the size and the speed of its vehicle.
struct GuidanceParams
{
  double waypoint_tolerance{ 1.0 };// [m] a waypoint passed within this distance is achieved
  double cross_track_deadband{ 1.0 };// [m] a vehicle within this distance of the path is on it
  // [m] Each update searches for the progress along the path only this far from the last progress. Thus a path that
  // passes near itself does not take the progress to its other part.
  double projection_window{ 5.0 };
  // Recovery: past recovery_distance beyond the deadband, the speed reference decreases to recovery_speed_floor. Thus a
  // vehicle that slid off its path (for example on ice) slows and rejoins. It does not chase a reference that jumps.
  double recovery_distance{ 4.0 };// [m]
  double recovery_speed_floor{ 0.15 };// fraction of the profiled speed at full cross-track error
  // Arrival at the end of an open route: the vehicle stays within waypoint_tolerance of the final waypoint, slower than
  // stopped_speed, for arrival_dwell.
  double stopped_speed{ 0.2 };// [m/s]
  double arrival_dwell{ 1.0 };// [s]
  // [m] At the start of a course, the waypoints more than this distance behind the vehicle count as passed.
  double pass_margin{ 0.5 };
  // What makes evidence that the vehicle cannot make its route (see ImpasseMonitor). The guidance only reports it.
  ImpasseMonitorParams impasse{};
  // [s] Solves that fail without a usable solve between them for this time engage the emergency stop.
  double solver_failure_time{ 0.5 };
  // [m] The vehicle stops this far short of the place where its outline first covers lethal ground of the local costmap,
  // or breaks a zone. It adds two standard deviations of its position.
  double lethal_margin{ 1.0 };
  // [m/s] The fastest that a heading command drives the vehicle out of a zone.
  double nudge_speed{ 1.0 };
  // [m] The standard deviation of the position in dead reckoning. Past the first, the vehicle drives slower as it
  // grows. Past the second, the position is lost: the vehicle stops. It goes on when a fix corrects the position, or
  // when the deviation is below the first again.
  double slowing_position_deviation{ 2.5 };
  double most_position_deviation{ 5.0 };
  // The share of the speed that the vehicle keeps while the estimate comes from the backup of its own filter. The next
  // failure has no backup.
  double backup_speed_share{ 0.5 };
  // [s] The vehicle takes about this long to swing from the drive to the brakes. A stop short of a zone or of lethal
  // ground starts earlier by the distance that it covers in that time.
  double brake_reaction_time{ 0.7 };
  // [m/s] The speed of a vehicle whose heading is not aligned yet, and near a zone on its way back to its course.
  double crawl_speed{ 1.0 };
  // A vehicle looks for what it must stop short of as far ahead as least_look_ahead [m] and the distance in which
  // look_ahead_braking [m/s²] stops it.
  double least_look_ahead{ 10.0 };
  double look_ahead_braking{ 0.5 };
  // How much the ground that the vehicle sensed or learned moves the speed plan away from the ground of its map, where it
  // is better and where it is worse (see FoundGround): 0 for the ground of the map, 1 for the ground that it found.
  // Ground that it only learned to be better has its own share.
  double better_ground_share{ 1.0 };
  double better_learned_share{ 0.0 };
  double worse_ground_share{ 1.0 };
  // How the vehicle takes cheaper ground beside its path.
  ShiftParams shift{};
  // How the vehicle eases a step of its position or heading (see PoseSmoother). Its largest_offset is not used: a step
  // of more than recovery_distance ends at once.
  PoseSmootherParams smoothing{};

  auto operator==(const GuidanceParams&) const -> bool = default;
};

// What the runtime or the simulation measured at one control cycle.
// The waypoint mission settings of the guidance settings.
auto mission_params(const GuidanceParams& params) -> WaypointMissionParams;

struct GuidanceObservation
{
  StateEstimate estimate;// the state of the vehicle, at the time that the sensors read it
  std::optional<ImuReading> imu{};
  GroundEstimate ground{};// what the vehicle learned of the ground, with the readings of this cycle
  // From the pose of the estimate to the smooth pose that the controller steers by (see PoseSmoother).
  PoseOffset smooth_offset{};
};

// Impasse evidence from the drive, with what the guidance knows of the place. The planner judges the rest of the route
// from it.
struct ImpasseReport
{
  ImpasseEvidence evidence;
  double progress{};// [m] of the vehicle along the path (GuidanceStatus::progress)
  std::optional<Impasse> blocked{};// what blocked the course ahead (GuidanceStatus::blocked)
};

// What the guidance reports to a supervisor.
struct GuidanceStatus
{
  GuidanceMode mode{ GuidanceMode::heading_speed };
  Gear gear{ Gear::drive };
  // Whether the vehicle drives, stops or holds, and why. The stop is the one that satisfies all stop requests of the
  // cycle (see resolve_stops).
  MotionState motion{};
  // In Park: the vehicle stayed slower than stopped_speed for arrival_dwell.
  bool parked{ false };
  // On a route of waypoints, from the measured position:
  double progress{};// [m] distance along the path of the projection of the vehicle, wrapped on a closed path
  double traveled{};// [m] distance along the path that the vehicle covered since the start, not wrapped
  double lateral_error{};// [m] distance from the path that the vehicle follows, positive to the left of it
  // [m] How far the vehicle follows its path to the side, on cheaper ground: positive to the left. Zero on the path.
  double shift{};
  std::size_t next_waypoint{};
  int laps{};
  // On an open route: the progress reached the end of the path. The vehicle can still move.
  bool path_end_reached{ false };
  // On an open route: the vehicle stopped within the tolerance of the final waypoint and stayed there for the dwell.
  bool arrived{ false };
  // An emergency stop is latched: the gear is Park, the stop is urgent, and Drive is refused until the release.
  bool emergency_stopped{ false };
  std::optional<EmergencyStopCause> emergency_stop_cause;// while emergency_stopped
  // The number of the last route sent (follow_waypoints or append_waypoints), from 1. Zero before the first route.
  int route{};
  // The waypoints passed on all routes since the start, with the route and the index that each came from.
  std::vector<LoggedWaypoint> waypoint_log;
  std::vector<ImpasseReport> impasse_reports;
  // Lethal ground of the local costmap or a zone, on the course ahead or on the commanded heading. The
  // vehicle stops short of it and holds there until it clears or a new command comes. Kind lethal_ground, keep_out or
  // keep_in. The distance is where the outline first covers the lethal ground or breaks the zone: along the path on a
  // route, from the vehicle on a heading command.
  std::optional<Impasse> blocked;
  // True while the vehicle is at rest at its stop short of the block and the guidance holds it there.
  bool held_short{};
  // The outline of the vehicle is in a keep-out zone, or outside the keep-in zones. In Drive, the vehicle stops as an
  // urgent stop brakes and holds. Only a route or a heading command that it took while it was in the zone drives it out
  // (a heading command: at nudge_speed at most). It is not latched: it ends when the zones change or the vehicle is out.
  std::optional<costmap::ZoneKind> zone_breach;
  // The vehicle moves, and the guidance brakes with an urgent stop for a zone breach, or for a zone or lethal ground
  // that is nearer than the planned braking. In Park too, where `blocked` stays empty.
  bool urgent_stop{};
};

// Turns the guidance command (a heading and a speed, or a route of waypoints) and the measurements of each control
// cycle into the reference trajectory of the controller. The reference starts at the smooth position. The progress, the
// zones, the lethal ground and the places of the stops go by the position of the estimate: smoothing must not hide
// where the vehicle is. It uses no plant, no simulated sensor and no simulation clock,
// so a simulation and a vehicle runtime use it the same way.
class GuidanceRunner
{
public:
  explicit GuidanceRunner(const GuidanceParams& params)
    : params_{ params }, recovery_{ recovery_params(params) }, impasse_{ params.impasse }
  {
    shifts_.set_params(params.shift);
  }

  void command_heading_speed(const HeadingSpeedCommand& command);
  // Drops the route or the heading command. The vehicle holds where it stands until the next command. Throws
  // std::logic_error while the vehicle moves: without its route it has no path to stop along.
  void clear_command();
  // Park stops the vehicle and holds it. Drive follows the command again: on a route, from the vehicle's projection.
  // Throws std::logic_error for Drive during an emergency stop.
  void set_gear(Gear gear);
  // Stops the vehicle as an urgent stop brakes, along its path (on its heading when it faces away from the path, or in
  // heading mode), holds it, and latches: the gear is Park until release_emergency_stop. Routes and heading commands
  // are still taken, and the vehicle stays stopped.
  void emergency_stop(EmergencyStopCause cause = EmergencyStopCause::operator_command);
  // Ends the emergency stop. The gear stays Park.
  void release_emergency_stop();
  // Tells the guidance whether the controller's solve of the cycle measured at `measured_at` gave a usable command.
  // Solves that fail without a break for params().solver_failure_time engage the emergency stop.
  void report_solve(double measured_at, bool usable);
  // Throws std::invalid_argument when there are fewer than two distinct waypoints.
  void follow_waypoints(const std::vector<Waypoint>& waypoints, PathClosure closure, const SpeedProfileParams& profile);
  // Adds `waypoints` after the last waypoint of the open route, as a new route. The course starts again at the
  // vehicle's position and goes through the waypoints not yet passed, then the new ones. Thus the path stays smooth
  // across the join, and the vehicle does not stop at the old end. After arrival, the new course starts from rest.
  // With no route, the new waypoints become the route, from the vehicle's position. Throws std::invalid_argument on a
  // closed route, and when the course has fewer than two distinct waypoints.
  void append_waypoints(const std::vector<Waypoint>& waypoints);
  // The waypoints of the course that append_waypoints(waypoints) follows, from the state of now. The runner does not
  // change. Throws as append_waypoints does.
  [[nodiscard]] auto waypoints_after_append(const std::vector<Waypoint>& waypoints) const -> std::vector<Waypoint>;

  // The same as follow_waypoints and append_waypoints, with a course that is ready. To build a long course takes seconds,
  // so the planner builds it, and the control cycle does not wait.
  // - The course of an append goes through waypoints_after_append(waypoints) of an earlier state. The vehicle can have
  //   passed some of those waypoints since. The log does not take them again.
  // - The runner builds a new course, as append_waypoints does, when the ready one does not fit the state of now: the
  //   vehicle is off it, or other waypoints are left.
  void follow_course(Course course);
  void append_course(Course course, const std::vector<Waypoint>& waypoints);
  // Starts the route again from its beginning, with the same course. Keeps the command. Clears the waypoint log.
  void reset();
  // The estimator starts again: the vehicle crawls until the heading is aligned.
  void restart_estimate()
  {
    heading_aligned_ = false;
    position_lost_ = false;
  }
  void set_params(const GuidanceParams& params);
  // The direction in which the vehicle travels from now on. The observations and the references are in its travel frame
  // (see travel_frame.hpp): the heading of a heading command and the way along a route are the direction of travel. The
  // profiles, the outline and the states that go in and out of the other functions are those of the vehicle in its
  // base_link. In reverse, the vehicle drives at most at SpeedProfileParams::max_reverse_speed on its route.
  void set_travel_direction(TravelDirection direction);
  // The profile of the route, and the braking limits of a stop in Park.
  void set_speed_profile(const SpeedProfileParams& profile);
  [[nodiscard]] auto speed_profile() const -> const SpeedProfileParams& { return body_profile_; }
  // The local costmap (a rolling window) that guidance checks the course against while it drives. It is in the frame
  // `odom`. Each update moves it to the vehicle. Empty: no check. The controller never reads it.
  void set_local_costmap(std::shared_ptr<costmap::Costmap> costmap) { local_costmap_ = std::move(costmap); }
  // The ground of the local map, in the frame `odom`. The speed plan ahead goes by what the vehicle sensed or learned of
  // it. Empty: it goes by the ground of the course alone.
  void set_local_ground(std::shared_ptr<const costmap::GroundMap> ground) { local_ground_ = std::move(ground); }
  // What the ground of the local map costs on a heading, more than its cells say. The choice of a shift counts it. Empty:
  // the cells alone count.
  void set_heading_surcharge(HeadingSurcharge surcharge) { heading_surcharge_ = std::move(surcharge); }
  // The local costmap, or null without one.
  [[nodiscard]] auto local_costmap() const -> const costmap::Costmap* { return local_costmap_.get(); }
  // Where the frame of the local costmap lies in `map`, by the estimate of the last update.
  [[nodiscard]] auto odom_to_map() const -> const FrameTransform& { return odom_to_map_; }

  // The zones that the vehicle keeps its outline out of or in, and that outline. A change of the zones ends the
  // permission of a route to drive out of a zone.
  void set_zones(std::vector<costmap::Zone> zones, costmap::Footprint footprint);

  // A place on the course where the vehicle can wait for a new route.
  struct WaitingPlace
  {
    double distance{};// [m] along the course
    VehicleState vehicle;// the state of the vehicle when it waits there
  };
  // The nearest place on the course where the vehicle can stop in comfort, but not past its stop short of a block. For a
  // vehicle at rest or off its course, it is where the vehicle is. Empty without a course.
  [[nodiscard]] auto waiting_place() const -> std::optional<WaitingPlace>;
  // Makes the vehicle stop at `distance` [m] along the course and wait there. Empty: it goes on. A new command ends the
  // wait.
  void wait_at(std::optional<double> distance) { wait_at_ = distance; }

  // The reference for a controller with `steps` steps of `dt` [s].
  auto update(const GuidanceObservation& observation, int steps, double dt) -> ReferenceTrajectory;

  // The course beside the route that the vehicle follows, or null while it follows the route itself.
  [[nodiscard]] auto course_beside() const -> const FollowedCourse* { return route() ? shifts_.followed() : nullptr; }

  // [m] How far to each side of `course` the vehicle can go on cheaper ground. Zero: it stays on it.
  [[nodiscard]] auto corridor_of(const Course& course) const -> double;
  // The place at `distance` along the route, on the course that the vehicle follows there.
  [[nodiscard]] auto place_on_route(double distance) const -> PathPoint;

  [[nodiscard]] auto params() const -> const GuidanceParams& { return params_; }
  [[nodiscard]] auto status() const -> const GuidanceStatus& { return status_; }
  // Whether the vehicle drives its command out of the zone that it was in when it took the command.
  [[nodiscard]] auto leaving_zone() const -> bool { return has_command() and leaving_zone_.value_or(false); }
  // The vehicle's state in the last update, in the travel frame. Empty before the first one.
  [[nodiscard]] auto last_measured() const -> const std::optional<VehicleState>& { return last_measured_; }
  // The heading command. At rest on heading zero while the vehicle has another command or none.
  [[nodiscard]] auto heading_command() const -> HeadingSpeedCommand;
  // The progress of the route, from the measurements. Null without a route.
  [[nodiscard]] auto mission() const -> const WaypointMission* { return route(); }
  // The route and index of each waypoint of the course. Empty for the start that the guidance put at the vehicle.
  [[nodiscard]] auto course_origins() const -> const std::vector<std::optional<WaypointOrigin>>& { return log_.origins(); }

private:
  struct RoutePoint
  {
    Waypoint waypoint;
    std::optional<WaypointOrigin> origin;

    [[nodiscard]] auto is_at(const Waypoint& place) const -> bool;
  };
  // The origin of each waypoint of a course, for the waypoint log.
  using Origins = std::vector<std::optional<WaypointOrigin>>;

  // A profile of the vehicle in its base_link, in the travel frame.
  [[nodiscard]] auto in_travel(const SpeedProfileParams& profile) const -> SpeedProfileParams;
  static auto route_points(const std::vector<Waypoint>& waypoints, int route) -> std::vector<RoutePoint>;

  [[nodiscard]] auto append_points(const std::vector<Waypoint>& waypoints, int route) const -> std::vector<RoutePoint>;
  [[nodiscard]] auto shape_of_leg(std::size_t index) const -> std::vector<RoutePoint>;
  static auto origins_on(const Course& course, const std::vector<RoutePoint>& points) -> Origins;
  [[nodiscard]] auto origins_left_on(const Course& course, const std::vector<RoutePoint>& points) const
    -> std::optional<Origins>;
  [[nodiscard]] auto is_between(const Course& course, std::size_t first_left) const -> bool;
  void build_course(const std::vector<RoutePoint>& points,
    PathClosure closure,
    const SpeedProfileParams& profile,
    std::optional<double> most_offset,
    int route);
  // The limit of the shift that is left of the route, for a course that goes on from it.
  [[nodiscard]] auto most_offset_left() const -> std::optional<double>;
  void start_course(Course course, Origins origins, int route);
  void log_passed_waypoints();
  [[nodiscard]] auto has_command() const -> bool { return not std::holds_alternative<std::monostate>(command_); }
  // The route that the vehicle follows, or null.
  [[nodiscard]] auto route() const -> const WaypointMission* { return std::get_if<WaypointMission>(&command_); }
  [[nodiscard]] auto route() -> WaypointMission* { return std::get_if<WaypointMission>(&command_); }

  // How the vehicle follows its command in this cycle: along its course, or on a heading.
  struct DrivePlan
  {
    std::optional<HeadingSpeedCommand> heading{};// what the vehicle does in place of tracking its course
    double speed_scale{ 1.0 };// fraction of the profiled speed on the course
    std::optional<StopRequest> stop{};
    double position{};// [m] of the vehicle, as the place of the stop counts it
  };
  [[nodiscard]] auto standing_stops(const StateEstimate& estimate) const -> std::vector<StopRequest>;
  [[nodiscard]] auto park_stop_ahead(const GuidanceObservation& observation) -> std::optional<StopRequest>;
  [[nodiscard]] auto plan_drive(const GuidanceObservation& observation) -> DrivePlan;
  [[nodiscard]] auto plan_course(const GuidanceObservation& observation) -> DrivePlan;
  [[nodiscard]] auto plan_heading(const GuidanceObservation& observation, HeadingSpeedCommand command) -> DrivePlan;
  void report_motion();
  // The vehicle follows its designated course, or a course beside it (see ShiftPlanner). Stops, blocks, the path error
  // and the reference count along the followed course. The progress, the waypoints and what the guidance reports count
  // along the designated one.
  void choose_shift(const GuidanceObservation& observation);
  [[nodiscard]] auto followed_course() const -> const Course&;
  [[nodiscard]] auto followed_progress() const -> double;
  [[nodiscard]] auto as_followed(double designated) const -> double;
  [[nodiscard]] auto as_designated(double followed) const -> double;
  void track_from(const GuidanceObservation& observation);
  [[nodiscard]] auto tracked_place(const std::optional<double>& place) const -> std::optional<double>;
  [[nodiscard]] auto reference_for(const DrivePlan& plan, const GuidanceObservation& observation, int steps, double dt)
    const -> ReferenceTrajectory;
  void report_progress();
  void watch_for_arrival(const GuidanceObservation& observation);
  void watch_for_parked(const GuidanceObservation& observation);
  void watch_for_breach(const VehicleState& measured);
  [[nodiscard]] auto must_stop_in_zone(const VehicleState& measured) const -> bool;
  [[nodiscard]] auto must_brake_hard_off_course(const GuidanceObservation& observation) -> bool;
  [[nodiscard]] auto stop_way(const VehicleState& measured) const -> StopWay;
  [[nodiscard]] auto stop_reference(const StopRequest& stop,
    double speed_scale,
    const GuidanceObservation& observation,
    int steps,
    double dt) const -> ReferenceTrajectory;
  [[nodiscard]] auto heading_reference(const DrivePlan& plan,
    const GuidanceObservation& observation,
    int steps,
    double dt) const -> ReferenceTrajectory;
  [[nodiscard]] auto course_reference(const DrivePlan& plan,
    const GuidanceObservation& observation,
    int steps,
    double dt) const -> ReferenceTrajectory;
  // The way back to the course of a vehicle that is off it, kept short of the zones and the lethal ground ahead of the
  // vehicle. Empty when nothing is near ahead, or when the vehicle is on its course, which watch_course_ahead checks.
  struct WayBack
  {
    double speed{};// [m/s] the speed from which the vehicle can stop short of what is ahead
    std::optional<DrivePlan> instead;// what the vehicle does in place of tracking its course
  };
  auto way_back_to_course(const GuidanceObservation& observation, const PathPoint& nearest) -> std::optional<WayBack>;
  [[nodiscard]] auto straight_ahead(const VehicleState& measured, double reach) const -> std::optional<Impasse>;
  [[nodiscard]] auto block_on_heading(const VehicleState& measured, double heading, double radius, double reach, bool leaving)
    const -> std::optional<Impasse>;
  [[nodiscard]] auto lethal_ground_on_heading(const VehicleState& measured, double heading, double radius, double reach) const
    -> std::optional<double>;
  [[nodiscard]] auto facing_away_from_path(const VehicleState& measured, const PathPoint& nearest) const -> bool;
  void watch_for_impasse(const GuidanceObservation& observation, const ReferenceTrajectory& reference);
  void watch_course_ahead(const VehicleState& measured);
  [[nodiscard]] auto block_on_course(const VehicleState& measured) -> std::optional<Impasse>;
  [[nodiscard]] auto follows_path(const VehicleState& measured) const -> bool;
  [[nodiscard]] auto turn_radius(double speed, const std::optional<double>& grip) const -> double;
  [[nodiscard]] auto lethal_ground_ahead(const VehicleState& measured) -> std::optional<double>;
  [[nodiscard]] auto ahead_on_course(double distance) const -> double;
  [[nodiscard]] auto held_short_of_block(const VehicleState& measured) const -> bool;
  [[nodiscard]] auto at_route_end(const VehicleState& measured) const -> bool;
  void restart_reports();
  [[nodiscard]] static auto recovery_params(const GuidanceParams& params) -> RecoveryGovernorParams;

  GuidanceParams params_;
  GuidanceStatus status_{};
  std::variant<std::monostate, HeadingSpeedCommand, WaypointMission> command_;
  RecoveryGovernor recovery_;
  ImpasseMonitor impasse_;
  std::optional<double> stopped_since_;// [s] when the vehicle last stopped within the tolerance of the end
  TravelDirection direction_{ TravelDirection::forward };
  SpeedProfileParams body_profile_{};// as the vehicle has it in its base_link
  SpeedProfileParams profile_{};// in the travel frame: that of the route, and the braking limits of a stop in Park
  std::optional<double> parked_since_;// [s] in Park: when the vehicle last became slower than stopped_speed
  WaypointLog log_;
  std::optional<VehicleState> last_measured_;
  // Moves the local costmap to the vehicle.
  void center_local_costmap(const VehicleState& measured);

  std::shared_ptr<costmap::Costmap> local_costmap_;
  std::shared_ptr<const costmap::GroundMap> local_ground_;
  HeadingSurcharge heading_surcharge_;
  FrameTransform odom_to_map_{};
  ZoneGuard zones_;
  ShiftPlanner shifts_;
  double beside_progress_{};// [m] along the course beside the route, while there is one
  [[nodiscard]] auto careful_speed(const StateEstimate& estimate, double speed) const -> double;

  // Whether the vehicle drives its command (a route or a heading) out of the zone that it was in when it took the
  // command. Empty until the first measurement on the command.
  std::optional<bool> leaving_zone_;
  std::optional<double> stop_at_;// [m] along the path: the stop short of the block, or where the vehicle waits
  std::optional<double> wait_at_;// [m] along the path
  double stop_margin_{};// [m] lethal_margin and two standard deviations of the position
  std::optional<double> block_at_;// [m] along the path (not wrapped)
  bool heading_aligned_{ false };// the estimator aligned the heading since it started
  bool position_lost_{ false };
  struct SlowingOnBackup
  {
    double reduction{};// [m/s] what the vehicle took off its speed
    double updated_at{};// [s]
  };
  void slow_on_backup(const StateEstimate& estimate);
  void report_stop_latch();
  [[nodiscard]] auto found_ground() const -> std::optional<FoundGround>;
  [[nodiscard]] auto profile_on_found_ground() const -> SpeedProfileParams;
  std::optional<SlowingOnBackup> slowing_on_backup_;// while the estimate comes from the backup
  VehicleState tracked_;// the measured state at the smooth position
  double tracked_progress_{};// [m] of the smooth position along the path
  std::optional<double> last_grip_;// the learned grip in the last update
  EmergencyStopLatch stop_latch_;
};

}// namespace control
