#pragma once

#include <cstdint>
#include <optional>

#include "control/drive_command.hpp"
#include "control/guided_drive.hpp"

namespace control {

// The limits of the command gate. Usable limits are finite, from zero to 1e6, and the stop deceleration, the command
// timeout and the period are above zero.
struct CommandGateLimits
{
  double most_speed{ 4.0 };// [m/s] forward
  double most_reverse_speed{ 0.0 };// [m/s] backward, positive. Zero: the vehicle drives forward only.
  double most_yaw_rate{ 2.0 };// [rad/s] to each side
  double most_yaw_acceleration{ 15.0 };// [rad/s²] how fast the commanded yaw rate can change
  double stop_deceleration{ 2.5 };// [m/s²] of the stop that the gate makes
  double command_timeout{ 0.3 };// [s] an older command is not valid
  double period{ 0.05 };// [s] between two calls. It times the stop when the clock is not usable.

  auto operator==(const CommandGateLimits&) const -> bool = default;
};

[[nodiscard]] auto are_usable(const CommandGateLimits& limits) -> bool;

enum class GateMode : std::uint64_t {
  waiting = 0,// for the first command
  passing = 1,
  stopping = 2,// also at rest, until the release
};

// What the gate gave last. It is all that the gate remembers.
struct GateState
{
  GuidedCommand command{};
  double time{};// [s]
  GateMode mode{ GateMode::waiting };

  auto operator==(const GateState&) const -> bool = default;
};

struct GateInput
{
  GuidedCommand command{};
  double command_time{};// [s] when the controller gave the command, on the clock of `now`
  double now{};// [s]
  bool release{ false };// ends the stop, once the gate commands no speed and the command is valid
};

// One step of the gate. The new state holds the command for the drive. For any bits of the arguments:
// - The command is finite, and within the range limits when the limits are usable.
// - The speed changes its sign only through a command of no speed: a command for the other direction first gives zero.
// - The yaw rate changes at most by most_yaw_acceleration times the time since the last step.
// - A valid command within all limits passes unchanged. A valid command outside them becomes the nearest within them.
// - A command that is not finite, too old or from the future, and a clock that does not move forward, start the stop.
//   The speed falls toward zero with stop_deceleration, or faster when a valid command is slower. The yaw rate falls
//   with it, so the curvature stays.
// - The speed does not grow again before the release.
// - Limits or a state that are not usable give no speed and no yaw rate at once.
// The step is in Ada. assured-command_gate.ads states this as a contract, which GNATprove proves.
[[nodiscard]] auto gate_step(const GateState& last, const GateInput& input, const CommandGateLimits& limits) -> GateState;

// The last step before the drive: it guards the commands that go to an autopilot in guided mode. The sender of the
// commands calls update() at a fixed rate, also when the controller gives no new command.
class CommandGate
{
public:
  // Throws std::invalid_argument for limits that are not usable, as set_limits does.
  explicit CommandGate(const CommandGateLimits& limits);
  void set_limits(const CommandGateLimits& limits);
  [[nodiscard]] auto limits() const -> const CommandGateLimits& { return limits_; }

  // The direction in which the vehicle travels: the gate lets no speed of the other direction pass. Forward at the start,
  // and it stays through a reset.
  void set_travel_direction(TravelDirection direction);

  // The newest command of the controller, and when the controller gave it [s].
  void take(const GuidedCommand& command, double time);

  // The command for the drive at `now` [s]. Empty before the first command. Call it once for each time.
  [[nodiscard]] auto update(double now) -> std::optional<GuidedCommand>;

  // Lets the next update() end the stop. It does so only when the gate commands no speed and the command is valid.
  void release() { release_ = true; }
  [[nodiscard]] auto is_stopping() const -> bool { return state_.mode == GateMode::stopping; }
  // Waits for a first command again.
  void reset();

private:
  struct TimedCommand
  {
    GuidedCommand command;
    double time{};// [s]
  };
  [[nodiscard]] auto limits_of_direction() const -> CommandGateLimits;

  CommandGateLimits limits_;
  TravelDirection direction_{ TravelDirection::forward };
  GateState state_{};
  std::optional<TimedCommand> newest_;
  bool release_{ false };
};

}// namespace control
