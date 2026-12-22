#pragma once

#include <expected>
#include <optional>
#include <utility>
#include <vector>

#include "control/control_cycle_input.hpp"
#include "control/drive_interface.hpp"
#include "control/ground_estimate.hpp"
#include "control/ground_estimator.hpp"
#include "control/ground_recorder.hpp"
#include "control/guidance_runner.hpp"
#include "control/local_ground.hpp"
#include "control/state_estimate.hpp"
#include "control/tracking_controller.hpp"
#include "control/vehicle_state.hpp"

namespace control {

// Why a control cycle gave no command: the estimate states that this quantity must not be used.
enum class NoCommand { position_invalid, heading_invalid, speed_invalid };

// The control side of a vehicle: the guidance, the ground estimator, the controller and the drive interface. Each
// control cycle turns the estimate and the readings into the command of the drive. It has no I/O and no clock, so a
// vehicle and the simulation run it the same way: they read the sensors, call cycle() at the control rate and send the
// command.
template<TrackingController Controller, LearnsGround Ground = NoGroundEstimator, DriveInterface Drive = DirectDrive>
class ControlRuntime
{
public:
  using Command = typename Drive::Command;

  ControlRuntime(const GuidanceParams& guidance, Controller controller, Ground ground = {}, Drive drive = {})
    : guidance_{ guidance }, ground_{ std::move(ground) }, controller_{ std::move(controller) },
      drive_{ std::move(drive) }
  {}

  // A cycle that gives no command changes nothing: the caller decides what the drive does without one.
  auto cycle(const ControlCycleInput& input) -> std::expected<Command, NoCommand>
  {
    if (const auto reason = unusable(input.estimate)) { return std::unexpected{ *reason }; }
    record_ground_of_last_cycle();
    last_estimate_ = input.estimate;
    predict_on_local_ground(input.estimate);
    // The guidance plans on the ground of the cycle before, and the controller on the ground of this cycle.
    reference_ = guidance_.update({ .estimate = input.estimate, .imu = input.imu, .ground = ground_.estimate() },
      controller_.horizon_steps(),
      controller_.step_dt());
    ground_.update(input, command_);
    last_output_ = controller_.compute(ControlRequest{ .estimate = input.estimate,
      .reference = reference_,
      .previous_command = command_,
      .elapsed = input.elapsed,
      .time = input.time,
      .imu = input.imu,
      .ground = ground_.estimate() });
    command_ = last_output_.command;
    guidance_.report_solve(input.estimate.valid_at, is_usable(last_output_.diagnostics.status));
    return drive_.command({ .output = last_output_,
      .measured = input.estimate.state,
      .plan_step = controller_.step_dt(),
      .period = input.elapsed });
  }

  // Starts the route again from its beginning, and forgets the last cycle and what the vehicle learned.
  void reset()
  {
    guidance_.reset();
    ground_.reset();
    start_ground_pass();
    controller_.reset();
    drive_.reset();
    command_ = {};
    reference_ = {};
    last_output_ = {};
    last_estimate_.reset();
  }

  // Replaces the route (see GuidanceRunner::follow_waypoints). The controller starts its plan again, and
  // the vehicle forgets the ground that it learned.
  void follow_waypoints(const std::vector<Waypoint>& waypoints, PathClosure closure, const SpeedProfileParams& profile)
  {
    guidance_.follow_waypoints(waypoints, closure, profile);
    ground_.reset();
    start_ground_pass();
    controller_.reset();
  }

  // Adds waypoints after the end of the open route (see GuidanceRunner::append_waypoints). The controller keeps its
  // plan and the vehicle keeps the ground that it learned.
  void append_waypoints(const std::vector<Waypoint>& waypoints)
  {
    guidance_.append_waypoints(waypoints);
    start_ground_pass();
  }

  // Records what each cycle measured of the ground, for the planner's map (see GroundRecorder). Empty: no recording.
  void set_ground_recorder(const std::optional<GroundRecorderParams>& params)
  {
    if (not params) {
      ground_recorder_.reset();
    } else if (not ground_recorder_ or ground_recorder_->params() != *params) {
      ground_recorder_.emplace(*params);
    }
  }

  // The ground readings of the stretches that the vehicle finished since the last call.
  auto take_ground_readings() -> std::vector<costmap::GroundReading>
  {
    return ground_recorder_ ? ground_recorder_->take() : std::vector<costmap::GroundReading>{};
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

  // Of the last cycle that gave a command:
  [[nodiscard]] auto command() const -> const ControlInput& { return command_; }
  [[nodiscard]] auto reference() const -> const ReferenceTrajectory& { return reference_; }
  [[nodiscard]] auto last_output() const -> const ControllerOutput& { return last_output_; }
  [[nodiscard]] auto last_estimate() const -> const std::optional<StateEstimate>& { return last_estimate_; }

  // What the vehicle learned of the ground, with the readings of the last cycle.
  [[nodiscard]] auto ground() const -> GroundEstimate { return ground_.estimate(); }

private:
  [[nodiscard]] static auto unusable(const StateEstimate& estimate) -> std::optional<NoCommand>
  {
    if (estimate.status.position == EstimateStatus::invalid) { return NoCommand::position_invalid; }
    if (estimate.status.heading == EstimateStatus::invalid) { return NoCommand::heading_invalid; }
    if (estimate.status.speed == EstimateStatus::invalid) { return NoCommand::speed_invalid; }
    return std::nullopt;
  }

  void predict_on_local_ground(const StateEstimate& estimate)
  {
    const auto ground = local_ground(estimate, local_ground_);
    if constexpr (PredictsOnGround<Ground>) { set_local_ground_of(ground_, ground); }
    if constexpr (PredictsOnGround<Controller>) { set_local_ground_of(controller_, ground); }
  }

  // The readings of the cycle before, at the pose and with the position deviation of its estimate.
  void record_ground_of_last_cycle()
  {
    if (not ground_recorder_ or not last_estimate_) { return; }
    const auto& estimate = *last_estimate_;
    const auto readings = ground_.estimate().readings;
    ground_recorder_->observe({ .x = estimate.state.x, .y = estimate.state.y, .yaw = estimate.state.yaw },
      estimate.position_standard_deviation(),
      readings.grip,
      readings.resistance);
  }

  void start_ground_pass()
  {
    if (ground_recorder_) { ground_recorder_->reset(); }
  }

  GuidanceRunner guidance_;
  Ground ground_;
  std::optional<GroundRecorder> ground_recorder_;
  Controller controller_;
  Drive drive_;
  LocalGroundOptions local_ground_{};
  ControlInput command_{};
  ReferenceTrajectory reference_;
  ControllerOutput last_output_;
  std::optional<StateEstimate> last_estimate_;
};

}// namespace control
