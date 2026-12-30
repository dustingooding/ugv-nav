#pragma once

#include <cstdint>

#include "assured/emergency_stop.hpp"
#include "assured/estimate_monitor.hpp"
#include "assured/estimate_switch.hpp"

// The safety decisions again, in C++. The tests compare the proven steps in Ada with them. They are not a part of the
// vehicle.
[[nodiscard]] auto reference_switch_step(const assured::SwitchState& last,
  const assured::Estimate& filter,
  const assured::Estimate& backup,
  double now,
  const assured::SwitchLimits& limits) -> assured::SwitchState;

[[nodiscard]] auto reference_monitor_step(const assured::MonitorState& last,
  const assured::Estimate& estimate,
  double now,
  std::uint64_t stopped) -> assured::MonitorDecision;

[[nodiscard]] auto reference_position_lost(bool was_lost,
  std::uint64_t status,
  double deviation,
  double slowing,
  double most) -> bool;

[[nodiscard]] auto reference_engage(const assured::StopState& last, std::uint64_t cause) -> assured::StopState;
[[nodiscard]] auto reference_release(const assured::StopState& last) -> assured::StopState;
[[nodiscard]] auto reference_request_gear(const assured::StopState& last, std::uint64_t gear) -> assured::StopState;
[[nodiscard]] auto reference_report_solve(const assured::StopState& last,
  double measured_at,
  bool usable,
  double failure_time) -> assured::StopState;
