#pragma once

#include <cstdint>
#include <optional>

#include "assured/emergency_stop.hpp"

namespace control {

// Whether the vehicle may move. The mode tells what the vehicle follows. The gear tells whether it follows it.
// - park: the vehicle stops as a comfortable stop brakes (see StopKind), and holds where it stopped. The command stays.
//   It brakes harder when a zone or lethal ground ahead needs it. During an emergency stop, it stops as an urgent stop
//   brakes.
// - drive: the vehicle follows the command.
enum class Gear : std::uint64_t { park = 0, drive = 1 };

// What engaged the emergency stop: the operator, solves of the controller that failed for the solver failure time, or
// an estimate that lost the speed or the heading of the vehicle.
enum class EmergencyStopCause : std::uint64_t { operator_command = 0, solver_failures = 1, state_lost = 2 };

// The latch of the emergency stop, with the gear.
// - While the emergency stop is latched, the gear is Park, and Drive is refused.
// - Only release() ends the emergency stop. The gear then stays Park.
// - The first cause stays until the release.
// - Solves that fail for the failure time without a usable one between them engage the emergency stop. Failures at a time
//   that is not a number engage it at once.
// The rules are in Ada. assured-emergency_stop.ads states them as contracts, which GNATprove proves.
class EmergencyStopLatch
{
public:
  void engage(EmergencyStopCause cause);
  void release();
  void request(Gear gear);
  // `measured_at` [s] is the time of the measurement that the solve is for.
  void report_solve(double measured_at, bool usable, double failure_time);

  [[nodiscard]] auto gear() const -> Gear;
  [[nodiscard]] auto is_latched() const -> bool;
  [[nodiscard]] auto cause() const -> std::optional<EmergencyStopCause>;// while it is latched

private:
  assured::StopState state_{ .gear = static_cast<std::uint64_t>(Gear::drive) };
};

}// namespace control
