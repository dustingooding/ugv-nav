#pragma once

#include <algorithm>
#include <cmath>
#include <expected>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

#include "control/control_cycle_input.hpp"
#include "control/drive_command.hpp"
#include "control/drive_interface.hpp"
#include "control/estimate_monitor.hpp"
#include "control/ground_estimate.hpp"
#include "control/ground_estimator.hpp"
#include "control/ground_in_frame.hpp"
#include "control/ground_recorder.hpp"
#include "control/guidance_runner.hpp"
#include "control/local_ground.hpp"
#include "control/local_map.hpp"
#include "control/pose_smoother.hpp"
#include "control/state_estimate.hpp"
#include "control/tracking_controller.hpp"
#include "control/travel_frame.hpp"
#include "control/vehicle_state.hpp"

namespace control {

// Why a control cycle gave no command: there was no usable estimate yet, because the estimate states that this quantity
// must not be used.
enum class NoCommand { position_invalid, heading_invalid, speed_invalid };

// A part of the control side with settings of the vehicle that depend on the direction of travel.
template<typename Part>
concept TravelsBothWays = requires(Part part) { part.set_travel_direction(TravelDirection::reverse); };

// The control side of a vehicle: the guidance, the ground estimator, the controller and the drive interface. Each
// control cycle turns the estimate and the readings into the command of the drive. It has no I/O and no clock, so a
// vehicle and the simulation run it the same way: they read the sensors, call cycle() at the control rate and send the
// command.
// The inputs and the command of a cycle, and what the runtime reports of it, are on the body of the vehicle: a vehicle
// that backs up has a speed below zero. The guidance, the ground estimator, the controller and the drive see the vehicle in
// its travel frame, where it always drives forward (see travel_frame.hpp).
template<TrackingController Controller, LearnsGround Ground = NoGroundEstimator, DriveInterface Drive = DirectDrive>
class ControlRuntime
{
public:
  using Command = typename Drive::Command;

  ControlRuntime(const GuidanceParams& guidance, Controller controller, Ground ground = {}, Drive drive = {})
    : guidance_{ guidance }, ground_{ std::move(ground) }, controller_{ std::move(controller) },
      drive_{ std::move(drive) }
  {}

  // Before the first usable estimate, a cycle gives no command and changes nothing: the caller decides what the drive
  // does without one. After it, each cycle gives a command. When the estimate loses a quantity, or its time does
  // not move forward for 0.3 s, the vehicle stops on the state that it carries on from its last one:
  // - without the position, by a comfortable stop that ends when the position is back,
  // - without the speed, the heading or a newer estimate, by the emergency stop. Until its release, the runtime does not
  //   use the estimate, also when it is back: a wrong speed could drive the vehicle.
  // A quantity with a value that is not finite is lost. EstimateMonitor decides this.
  auto cycle(ControlCycleInput input) -> std::expected<Command, NoCommand>
  {
    const bool was_blind = monitor_.is_blind();
    const auto [action, statuses] = monitor_.check(input.estimate, input.time, guidance_.status().emergency_stopped);
    input.estimate.status = statuses;
    if (const auto reason = reason_to_wait(action)) { return std::unexpected{ *reason }; }
    last_estimate_ = input.estimate;
    if (backs_up()) { input = in_travel_frame(std::move(input), Controller::turn_input); }
    if (monitor_.is_blind()) {
      guidance_.emergency_stop(EmergencyStopCause::state_lost);
    } else if (was_blind) {
      smoother_.reset();
    }
    ground_.set_braking_need(braking_need(input.estimate.state.speed));
    if (monitor_.is_blind()) {
      ground_.forget_last_cycle();
      return drive_by(carried_estimate(input.elapsed), std::nullopt, input);
    }
    predict_on_local_ground(input.estimate);
    ground_.update(input, command_);
    if (action == EstimateAction::use_without_position) {
      return drive_by(with_carried_position(input), input.imu, input);
    }
    record_ground(*last_estimate_, ground_.estimate().readings);
    return drive_by(input.estimate, input.imu, input);
  }

  // The direction in which the vehicle travels from now on. The heading of a heading command and the way along a route are
  // directions of travel. The vehicle keeps its route, its gear and the grip that it learned. The controller starts its
  // plan again, from the command that the drive has now: brakes that hold the vehicle go on holding it.
  // Throws std::logic_error while the vehicle moves.
  void set_travel_direction(TravelDirection direction)
  {
    if (direction == direction_) { return; }
    if (driven_by_ and std::abs(driven_by_->state.speed) >= guidance_.params().stopped_speed) {
      throw std::logic_error("stop the vehicle before you change its direction of travel");
    }
    travel(direction);
    command_.turn = in_body_frame(command_, Controller::turn_input).turn;
    if (driven_by_) { driven_by_->state = in_travel_frame(driven_by_->state); }
    reference_ = {};
    last_output_ = {};
    report_on_body();
  }
  [[nodiscard]] auto travel_direction() const -> TravelDirection { return direction_; }

  // Starts the route again from its beginning, in forward travel, and forgets the last cycle and what the vehicle learned.
  void reset()
  {
    travel(TravelDirection::forward);
    on_body_.reset();
    guidance_.reset();
    ground_.reset();
    start_ground_pass();
    controller_.reset();
    drive_.reset();
    command_ = {};
    reference_ = {};
    last_output_ = {};
    last_estimate_.reset();
    restart_estimate();
  }

  // Call it when the estimator starts again on purpose, for example with other sensors. As at the start, the next
  // cycles give no command until an estimate is usable, and the lack of one is no loss.
  void restart_estimate()
  {
    guidance_.restart_estimate();
    if (local_map_) { local_map_->start_odom(); }
    driven_by_.reset();
    monitor_.reset();
    ground_.forget_last_cycle();
    smoother_.reset();
  }

  // Replaces the route (see GuidanceRunner::follow_waypoints). The controller starts its plan again. The
  // vehicle keeps the ground that it learned: it stands or drives on the same ground.
  void follow_waypoints(const std::vector<Waypoint>& waypoints, PathClosure closure, const SpeedProfileParams& profile)
  {
    guidance_.follow_waypoints(waypoints, closure, profile);
    start_route();
  }
  // The same with a course that is ready (see GuidanceRunner::follow_course).
  void follow_course(Course course)
  {
    guidance_.follow_course(std::move(course));
    start_route();
  }

  // Adds waypoints after the end of the open route (see GuidanceRunner::append_waypoints). The controller keeps its
  // plan and the vehicle keeps the ground that it learned.
  void append_waypoints(const std::vector<Waypoint>& waypoints)
  {
    guidance_.append_waypoints(waypoints);
    start_ground_pass();
  }
  // The same with a course that is ready (see GuidanceRunner::append_course).
  void append_course(Course course, const std::vector<Waypoint>& waypoints)
  {
    guidance_.append_course(std::move(course), waypoints);
    start_ground_pass();
  }

  // See GuidanceRunner::wait_at.
  void wait_at(std::optional<double> distance) { guidance_.wait_at(distance); }

  // Records what each cycle measured of the ground, for the local map and the planner's map (see GroundRecorder).
  // Empty: no recording.
  void set_ground_recorder(const std::optional<GroundRecorderParams>& params)
  {
    if (ground_recorder_ and params and ground_recorder_->params() == *params) { return; }
    untaken_readings_.clear();
    ground_recorder_ = params.transform([](const auto& recorder) { return GroundRecorder{ recorder }; });
  }

  // The ground readings of the stretches that the vehicle finished since the last call.
  auto take_ground_readings() -> std::vector<costmap::GroundReading> { return std::exchange(untaken_readings_, {}); }

  // The map around the vehicle on which the guidance checks the course (see GuidanceRunner::set_local_costmap). Each
  // ground reading goes onto it in the cycle that makes it. It stays through routes and resets. Empty: no map.
  void set_local_map(std::optional<LocalMap> map)
  {
    local_map_ = std::move(map);
    if (local_map_) { local_map_->set_travel_direction(direction_); }
    guidance_.set_local_costmap(local_map_ ? local_map_->costmap() : nullptr);
    guidance_.set_local_ground(local_map_ ? local_map_->shared_ground() : nullptr);
    guidance_.set_heading_surcharge(local_map_ ? local_map_->heading_surcharge() : HeadingSurcharge{});
  }

  // What the planner knows of the ground around the vehicle, for the local map (see LocalMap::take).
  void set_ground_snapshot(std::shared_ptr<const costmap::GroundSnapshot> snapshot)
  {
    if (local_map_) { local_map_->take(std::move(snapshot)); }
  }

  // How the controller and the ground estimator predict the ground (see local_ground).
  void set_local_ground(const LocalGroundOptions& options) { local_ground_ = options; }

  [[nodiscard]] auto guidance() -> GuidanceRunner& { return guidance_; }
  [[nodiscard]] auto guidance() const -> const GuidanceRunner& { return guidance_; }
  [[nodiscard]] auto controller() -> Controller& { return controller_; }
  [[nodiscard]] auto controller() const -> const Controller& { return controller_; }
  [[nodiscard]] auto ground_estimator() -> Ground& { return ground_; }
  [[nodiscard]] auto ground_estimator() const -> const Ground& { return ground_; }
  [[nodiscard]] auto drive() -> Drive& { return drive_; }
  [[nodiscard]] auto drive() const -> const Drive& { return drive_; }

  // Of the last cycle that gave a command, on the body of the vehicle:
  [[nodiscard]] auto command() const -> const ControlInput& { return on_body_ ? on_body_->output.command : command_; }
  [[nodiscard]] auto reference() const -> const ReferenceTrajectory& { return on_body_ ? on_body_->reference : reference_; }
  [[nodiscard]] auto last_output() const -> const ControllerOutput& { return on_body_ ? on_body_->output : last_output_; }
  // The estimate that the cycle got, also when it lost a quantity or its time stands still.
  [[nodiscard]] auto last_estimate() const -> const std::optional<StateEstimate>& { return last_estimate_; }

  // The state of the vehicle that the last cycle got. Before the first cycle: the origin of the map.
  [[nodiscard]] auto measured_state() const -> VehicleState
  {
    return last_estimate_ ? last_estimate_->state : VehicleState{};
  }
  // The speed profile of the vehicle (see GuidanceRunner::set_speed_profile).
  [[nodiscard]] auto speed_profile() const -> const SpeedProfileParams& { return guidance_.speed_profile(); }

  // What the vehicle learned of the ground, with the readings of the last cycle.
  [[nodiscard]] auto ground() const -> GroundEstimate { return ground_.estimate(); }

private:
  // What the guidance and the controller planned in the last cycle, on the body.
  struct BodyPlan
  {
    ReferenceTrajectory reference;
    ControllerOutput output;
  };

  [[nodiscard]] auto backs_up() const -> bool { return direction_ == TravelDirection::reverse; }

  void travel(TravelDirection direction)
  {
    direction_ = direction;
    guidance_.set_travel_direction(direction);
    if constexpr (TravelsBothWays<Ground>) { ground_.set_travel_direction(direction); }
    if constexpr (TravelsBothWays<Controller>) { controller_.set_travel_direction(direction); }
    if (local_map_) { local_map_->set_travel_direction(direction); }
    drive_.reset();
  }

  // In forward travel, the plan is on the body as it is.
  void report_on_body()
  {
    on_body_.reset();
    if (not backs_up()) { return; }
    on_body_ = BodyPlan{ .reference = in_body_frame(reference_),
      .output = in_body_frame(last_output_, Controller::turn_input) };
    on_body_->output.command = in_body_frame(command_, Controller::turn_input);
  }

  [[nodiscard]] auto braking_need(double speed) const -> BrakingNeed
  {
    constexpr double most_over_plan{ 0.5 };// [m/s]
    const auto* stopping = std::get_if<Stopping>(&guidance_.status().motion);
    const bool stops_urgently = stopping != nullptr and stopping->stop.kind == StopKind::urgent;
    if (monitor_.is_blind() or stops_urgently) { return BrakingNeed::urgent; }
    const bool outruns_plan =
      not reference_.points.empty() and speed > reference_.points.front().speed + most_over_plan;
    return outruns_plan ? BrakingNeed::more : BrakingNeed::planned;
  }

  static auto smoothing_params(const GuidanceParams& guidance) -> PoseSmootherParams
  {
    auto params = guidance.smoothing;
    params.largest_offset = guidance.recovery_distance;
    return params;
  }

  // The guidance, the controller and the drive for `estimate`, with the ground that the vehicle learned.
  auto drive_by(const StateEstimate& estimate, const std::optional<ImuReading>& imu, const ControlCycleInput& input)
    -> Command
  {
    driven_by_ = estimate;
    if (local_map_) {
      const costmap::Point place{ .x = estimate.state.x, .y = estimate.state.y };
      local_map_->move_to(transformed(place, estimate.odom_to_map.inverse()), estimate.odom_to_map);
    }
    const auto ground = ground_.estimate();
    smoother_.set_params(smoothing_params(guidance_.params()));
    const auto offset = smoother_.update(estimate);
    auto smooth = estimate;
    smooth.state = offset.applied_to(estimate.state);
    reference_ = guidance_.update({ .estimate = estimate, .imu = imu, .ground = ground, .smooth_offset = offset },
      controller_.horizon_steps(),
      controller_.step_dt());
    last_output_ = controller_.compute(ControlRequest{ .estimate = smooth,
      .reference = reference_,
      .previous_command = command_,
      .elapsed = input.elapsed,
      .time = input.time,
      .imu = imu,
      .ground = ground });
    command_ = last_output_.command;
    guidance_.report_solve(estimate.valid_at, is_usable(last_output_.diagnostics));
    const auto command = drive_.command({ .output = last_output_,
      .measured = estimate.state,
      .plan_step = controller_.step_dt(),
      .period = input.elapsed });
    if (not backs_up()) { return command; }
    report_on_body();
    return in_body_frame(command);
  }

  // The estimate of the last command, moved on by `elapsed` [s] with that command. Its speed falls at least as fast as
  // the stop plans: on an upward slope the command of a slow stop pushes the vehicle, and nothing shows its speed.
  [[nodiscard]] auto carried_estimate(double elapsed) const -> StateEstimate
  {
    auto estimate = *driven_by_;
    auto& state = estimate.state;
    state.x += state.speed * std::cos(state.yaw) * elapsed;
    state.y += state.speed * std::sin(state.yaw) * elapsed;
    const double acceleration = std::min({ 0.0, command_.acceleration, planned_acceleration() });
    state.speed = std::max(0.0, state.speed + acceleration * elapsed);
    estimate.valid_at += elapsed;
    return estimate;
  }

  // [m/s²] At the start of the last reference.
  [[nodiscard]] auto planned_acceleration() const -> double
  {
    const auto& points = reference_.points;
    if (points.size() < 2) { return 0.0; }
    return (points[1].speed - points[0].speed) / controller_.step_dt();
  }

  // The estimate of the cycle, with the position carried on from the last command.
  [[nodiscard]] auto with_carried_position(const ControlCycleInput& input) const -> StateEstimate
  {
    const auto carried = carried_estimate(input.elapsed);
    auto estimate = input.estimate;
    estimate.state.x = carried.state.x;
    estimate.state.y = carried.state.y;
    estimate.pose_covariance = carried.pose_covariance;
    estimate.odom_to_map = carried.odom_to_map;
    return estimate;
  }

  [[nodiscard]] static auto reason_to_wait(EstimateAction action) -> std::optional<NoCommand>
  {
    switch (action) {
    case EstimateAction::wait_for_position: return NoCommand::position_invalid;
    case EstimateAction::wait_for_heading: return NoCommand::heading_invalid;
    case EstimateAction::wait_for_speed: return NoCommand::speed_invalid;
    case EstimateAction::use:
    case EstimateAction::use_without_position:
    case EstimateAction::carry_on: break;
    }
    return std::nullopt;
  }

  void predict_on_local_ground(const StateEstimate& estimate)
  {
    const auto ground = local_ground(estimate, local_ground_);
    if constexpr (PredictsOnGround<Ground>) { set_local_ground_of(ground_, ground); }
    if constexpr (PredictsOnGround<Controller>) { set_local_ground_of(controller_, ground); }
  }

  void record_ground(const StateEstimate& estimate, const GroundReadings& readings)
  {
    if (not ground_recorder_) { return; }
    // The readings from before and after a step of the pose are at places that do not fit together.
    if (recorded_in_ != estimate.odom_to_map) { ground_recorder_->reset(); }
    recorded_in_ = estimate.odom_to_map;
    ground_recorder_->observe({ .x = estimate.state.x, .y = estimate.state.y, .yaw = estimate.state.yaw },
      estimate.position_standard_deviation(),
      readings.grip,
      readings.resistance);
    const auto finished = ground_recorder_->take();
    if (local_map_) {
      auto in_odom = finished;
      const auto map_to_odom = estimate.odom_to_map.inverse();
      for (auto& reading : in_odom) { reading.pose = transformed(reading.pose, map_to_odom); }
      local_map_->add_readings(in_odom);
    }
    untaken_readings_.insert(untaken_readings_.end(), finished.begin(), finished.end());
  }

  // The controller starts its plan again. The vehicle keeps the ground that it learned.
  void start_route()
  {
    start_ground_pass();
    controller_.reset();
  }

  void start_ground_pass()
  {
    if (ground_recorder_) { ground_recorder_->reset(); }
  }

  GuidanceRunner guidance_;
  Ground ground_;
  std::optional<GroundRecorder> ground_recorder_;
  std::vector<costmap::GroundReading> untaken_readings_;
  std::optional<LocalMap> local_map_;
  Controller controller_;
  Drive drive_;
  TravelDirection direction_{ TravelDirection::forward };
  FrameTransform recorded_in_{};// StateEstimate::odom_to_map at the last reading
  LocalGroundOptions local_ground_{};
  PoseSmoother smoother_;
  // In the travel frame:
  ControlInput command_{};
  ReferenceTrajectory reference_;
  ControllerOutput last_output_;
  std::optional<StateEstimate> driven_by_;// what the last command came from: the estimate, or a state carried on
  // On the body:
  std::optional<BodyPlan> on_body_;// in reverse
  std::optional<StateEstimate> last_estimate_;
  EstimateMonitor monitor_;
};

}// namespace control
