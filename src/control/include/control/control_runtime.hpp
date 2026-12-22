#pragma once

#include <algorithm>
#include <concepts>
#include <expected>
#include <optional>
#include <utility>
#include <vector>

#include "control/drive_interface.hpp"
#include "control/guidance_runner.hpp"
#include "control/local_ground.hpp"
#include "control/state_estimate.hpp"
#include "control/tracking_controller.hpp"
#include "control/vehicle_state.hpp"

namespace control {

// What the control side knows at one control cycle: the times, the state estimate and the readings of the sensors.
struct ControlCycleInput
{
  double time{};// [s] the time of this cycle
  double elapsed{};// [s] since the last cycle that gave a command
  StateEstimate estimate{};// with no estimate yet, each status is invalid
  std::optional<ImuReading> imu{};
  std::optional<Reading> turn{};// position of the turn actuator (see ControlRequest::measured_turn)
  std::optional<Reading> wheel_speed{};// [m/s] of the driven wheels or sides
  std::optional<DriveMeasurement> drive{};
};

// Why a control cycle gave no command: the estimate states that this quantity must not be used.
enum class NoCommand { position_invalid, heading_invalid, speed_invalid };

// The control side of a vehicle: the guidance, the controller and the drive interface. Each control cycle turns the
// estimate and the readings into the command of the drive. It has no I/O and no clock, so a vehicle and the simulation
// run it the same way: they read the sensors, call cycle() at the control rate and send the command.
template<TrackingController Controller, DriveInterface Drive = DirectDrive> class ControlRuntime
{
public:
  using Command = typename Drive::Command;

  ControlRuntime(const GuidanceParams& guidance, Controller controller, Drive drive = {})
    : guidance_{ guidance }, controller_{ std::move(controller) }, drive_{ std::move(drive) }
  {}

  // A cycle that gives no command changes nothing: the caller decides what the drive does without one.
  auto cycle(const ControlCycleInput& input) -> std::expected<Command, NoCommand>
  {
    if (const auto reason = unusable(input.estimate)) { return std::unexpected{ *reason }; }
    last_estimate_ = input.estimate;
    predict_on_local_ground(input.estimate);
    reference_ = guidance_.update(
      { .estimate = input.estimate, .imu = input.imu, .learned = learned_ground(), .readings = ground_readings() },
      controller_.horizon_steps(),
      controller_.step_dt());
    last_output_ = controller_.compute(ControlRequest{ .estimate = input.estimate,
      .reference = reference_,
      .previous_command = command_,
      .elapsed = input.elapsed,
      .time = input.time,
      .imu = input.imu,
      .measured_turn = input.turn,
      .wheel_speed = input.wheel_speed,
      .drive = input.drive });
    command_ = last_output_.command;
    guidance_.report_solve(input.estimate.valid_at, is_usable(last_output_.diagnostics.status));
    return drive_.command({ .output = last_output_,
      .measured = input.estimate.state,
      .plan_step = controller_.step_dt(),
      .period = input.elapsed });
  }

  // Starts the route again from its beginning, and forgets the last cycle and what the controller learned.
  void reset()
  {
    guidance_.reset();
    controller_.reset();
    drive_.reset();
    command_ = {};
    reference_ = {};
    last_output_ = {};
    last_estimate_.reset();
  }

  // Replaces the route (see GuidanceRunner::follow_waypoints). The controller starts its plan again.
  void follow_waypoints(const std::vector<Waypoint>& waypoints, PathClosure closure, const SpeedProfileParams& profile)
  {
    guidance_.follow_waypoints(waypoints, closure, profile);
    controller_.reset();
  }

  // How the controller predicts the ground (see local_ground).
  void set_local_ground(const LocalGroundOptions& options) { local_ground_ = options; }

  [[nodiscard]] auto guidance() -> GuidanceRunner& { return guidance_; }
  [[nodiscard]] auto guidance() const -> const GuidanceRunner& { return guidance_; }
  [[nodiscard]] auto controller() -> Controller& { return controller_; }
  [[nodiscard]] auto controller() const -> const Controller& { return controller_; }
  [[nodiscard]] auto drive() -> Drive& { return drive_; }
  [[nodiscard]] auto drive() const -> const Drive& { return drive_; }

  // Of the last cycle that gave a command:
  [[nodiscard]] auto command() const -> const ControlInput& { return command_; }
  [[nodiscard]] auto reference() const -> const ReferenceTrajectory& { return reference_; }
  [[nodiscard]] auto last_output() const -> const ControllerOutput& { return last_output_; }
  [[nodiscard]] auto last_estimate() const -> const std::optional<StateEstimate>& { return last_estimate_; }

  // The grip and the resistance that the controller learned, when it learns them. The reference plans within them. A
  // deceleration lower than the model gives zero resistance: the plan does not use ground that is easier than its map.
  [[nodiscard]] auto learned_ground() const -> LearnedGround
  {
    LearnedGround learned;
    if constexpr (requires { controller_.grip(); }) { learned.grip = controller_.grip(); }
    if constexpr (requires { controller_.disturbance(); }) {
      learned.resistance = std::max(0.0, controller_.disturbance());
    }
    return learned;
  }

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
    if constexpr (PredictsOnGround<Controller>) { set_local_ground_of(controller_, local_ground(estimate, local_ground_)); }
  }

  // What the controller measured of the ground in the cycle before, when it measures it.
  [[nodiscard]] auto ground_readings() const -> GroundReadings
  {
    GroundReadings readings;
    if constexpr (requires { controller_.grip_reading(); }) { readings.grip = controller_.grip_reading(); }
    if constexpr (requires { controller_.resistance_reading(); }) {
      readings.resistance = controller_.resistance_reading();
    }
    return readings;
  }

  GuidanceRunner guidance_;
  Controller controller_;
  Drive drive_;
  LocalGroundOptions local_ground_{};
  ControlInput command_{};
  ReferenceTrajectory reference_;
  ControllerOutput last_output_;
  std::optional<StateEstimate> last_estimate_;
};

}// namespace control
