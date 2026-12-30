#pragma once

#include <cstdint>

#include "assured/estimate_monitor.hpp"
#include "control/state_estimate.hpp"

namespace control {

// What the control side does with the estimate of a cycle.
enum class EstimateAction : std::uint64_t {
  wait_for_position = 0,// it waits for its first usable estimate, and the position is missing
  wait_for_heading = 1,
  wait_for_speed = 2,
  use = 3,
  use_without_position = 4,// it uses the estimate with a position carried on from the last command
  carry_on = 5,// the emergency stop, on a state carried on from the last command
};

struct EstimateDecision
{
  EstimateAction action{};
  EstimateStatuses statuses{};// of the estimate. A quantity whose value is not a finite number is invalid.
};

// Decides in each control cycle whether the control side can drive on the estimate.
// - Before the first usable estimate, it waits.
// - After it, each cycle gives a command. Without a usable speed or heading, with an estimate whose time does not move forward
//   for 0.3 s, or with a clock that is not usable or goes back, it carries the state on.
// - It then does not use an estimate again before the release of the emergency stop. Until then, the time of the estimate
//   can restart: after one time that was too far ahead, the release works.
// - Without a usable position alone, it uses the rest of the estimate.
// The rules are in Ada. assured-estimate_monitor.ads states them as a contract, which GNATprove proves.
class EstimateMonitor
{
public:
  // The decision for the control cycle at `time` [s].
  auto check(const StateEstimate& estimate, double time, bool emergency_stopped) -> EstimateDecision;
  // From the loss of the state until the release of the emergency stop.
  [[nodiscard]] auto is_blind() const -> bool { return state_.is_blind != 0; }
  // Waits for a first usable estimate again.
  void reset() { state_ = {}; }

private:
  assured::MonitorState state_{};
};

// [m] When a position that no fix corrects is lost: past `most`, and until it is below `slowing` again.
struct PositionLossLimits
{
  double slowing{};
  double most{};
};

// Whether the vehicle does not know well enough where it is: the estimate gives no position, or no fix corrects it and
// its standard deviation [m] is too large or not a finite number. A position that fixes correct is never lost: its
// deviation is what the receiver can do. At rest the deviation still changes by a little, so there are two limits.
[[nodiscard]] auto is_position_lost(bool was_lost,
  EstimateStatus position,
  double deviation,
  const PositionLossLimits& limits) -> bool;

}// namespace control
