#pragma once

#include <optional>

#include "control/command_gate.hpp"
#include "control/drive_command.hpp"
#include "control/state_estimate.hpp"
#include "control/vehicle_state.hpp"

namespace control {

// The limits of the direct gate. Usable limits are finite, from zero to 1e6, and the most braking, the most turn rate,
// the stop deceleration, the timeout and the period are above zero.
struct DirectGateLimits
{
  double most_drive{ 2.5 };// [m/s²] forward
  double most_braking{ 4.0 };// [m/s²] the full brakes, which also hold the vehicle at rest
  double most_turn{ 0.6 };// [rad] the steering angle, to each side
  double most_turn_rate{ 1.4 };// [rad/s] how fast the commanded turn can change
  double stop_deceleration{ 1.5 };// [m/s²] of the speed that the stop plans, and its braking
  double speed_allowance{ 0.3 };// [m/s] how far the measured speed can be above the plan before the stop brakes harder
  double speed_gain{ 2.0 };// [1/s] the braking that each m/s above that adds
  double rest_speed{ 0.1 };// [m/s] at most, the vehicle stands
  double timeout{ 0.3 };// [s] an older command is not valid, and an older speed is not known
  double period{ 0.05 };// [s] between two calls. It times the stop when the clock is not usable.

  auto operator==(const DirectGateLimits&) const -> bool = default;
};

[[nodiscard]] auto are_usable(const DirectGateLimits& limits) -> bool;

// What the gate gave last. It is all that the gate remembers.
struct DirectGateState
{
  ControlInput command{};
  double planned_speed{};// [m/s] of the stop. While commands pass: where a stop would start.
  double least_braking{};// [m/s²] of the stop
  double time{};// [s]
  GateMode mode{ GateMode::waiting };

  auto operator==(const DirectGateState&) const -> bool = default;
};

// The speed that the estimate states.
struct SpeedEstimate
{
  double value{};// [m/s]
  double valid_at{};// [s] on the clock of the gate
  EstimateStatus status{ EstimateStatus::invalid };
};

[[nodiscard]] auto speed_of(const StateEstimate& estimate) -> SpeedEstimate;

struct DirectGateInput
{
  ControlInput command{};
  double command_time{};// [s] when the controller gave the command, on the clock of `now`
  SpeedEstimate speed{};
  double now{};// [s]
  bool release{ false };// ends the stop, once the vehicle stands and the command is valid
};

// One step of the gate. The new state holds the command for the drive, the brakes and the steering. For any bits of the
// arguments:
// - The command is finite, and within the range limits when the limits are usable.
// - The turn changes at most by most_turn_rate times the time since the last step.
// - A valid command within all limits passes unchanged. A valid command outside them becomes the nearest within them.
// - A command that is not finite, too old or from the future, and a clock that does not move forward, start the stop:
//   - A planned speed falls to zero with stop_deceleration, from the last known speed. The estimate cannot hold it up.
//   - The gate brakes with stop_deceleration, or as hard as at the start of the stop when that is harder. A measured
//     speed above the plan and a valid command that brakes harder add to it. A measured speed below the plan changes
//     nothing.
//   - When the plan is at zero, the full brakes stop what is left and hold the vehicle.
//   - The wheels turn to straight.
// - The stop ends only with the release, when the plan is at zero and a usable speed shows that the vehicle stands.
// - Limits or a state that are not usable give the full brakes and straight wheels at once.
// The step is in Ada. assured-direct_gate.ads states this as a contract, which GNATprove proves.
[[nodiscard]] auto direct_gate_step(const DirectGateState& last,
  const DirectGateInput& input,
  const DirectGateLimits& limits) -> DirectGateState;

// The last step before the actuators in direct drive. The sender of the commands calls update() at a fixed rate, also
// when the controller gives no new command. CommandGate is the same for an autopilot, which has a speed loop of its own.
class DirectGate
{
public:
  // Throws std::invalid_argument for limits that are not usable, as set_limits does.
  explicit DirectGate(const DirectGateLimits& limits);
  void set_limits(const DirectGateLimits& limits);
  [[nodiscard]] auto limits() const -> const DirectGateLimits& { return limits_; }

  // The newest command of the controller, and when the controller gave it [s].
  void take(const DriveCommand& command, double time);
  // The newest speed of the estimate.
  void take(const SpeedEstimate& speed) { speed_ = speed; }

  // The command for the actuators at `now` [s], in the gear of the newest command. Empty before the first command.
  // Call it once for each time.
  [[nodiscard]] auto update(double now) -> std::optional<DriveCommand>;

  // Lets the next update() end the stop. It does so only when the vehicle stands and the command is valid.
  void release() { release_ = true; }
  [[nodiscard]] auto is_stopping() const -> bool { return state_.mode == GateMode::stopping; }
  // Waits for a first command again.
  void reset();

private:
  struct TimedCommand
  {
    DriveCommand command;
    double time{};// [s]
  };
  DirectGateLimits limits_;
  DirectGateState state_{};
  std::optional<TimedCommand> newest_;
  SpeedEstimate speed_{};
  bool release_{ false };
};

}// namespace control
