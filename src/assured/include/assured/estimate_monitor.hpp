#pragma once

#include <bit>
#include <cstdint>

#include "assured/estimates.hpp"

namespace assured {

// What the monitor of the estimate remembers.
struct MonitorState
{
  Freshness newest{};
  std::uint64_t has_driven{};// 1 once a cycle gave a command
  std::uint64_t is_blind{};// 0, or the control side does not use the estimate

  auto operator==(const MonitorState&) const -> bool = default;
};

struct MonitorDecision
{
  MonitorState state{};
  EstimateStatuses statuses{};// of the estimate, checked
  std::uint64_t action{};// control::EstimateAction

  auto operator==(const MonitorDecision&) const -> bool = default;
};

namespace c_interface {
extern "C" void assured_estimate_monitor_step(const MonitorState* last,
  const RawEstimate* estimate,
  std::uint64_t now,
  std::uint64_t stopped,
  MonitorDecision* decision) noexcept;
extern "C" auto assured_position_lost(std::uint64_t was_lost,
  std::uint64_t status,
  std::uint64_t deviation,
  std::uint64_t slowing,
  std::uint64_t most) noexcept -> std::uint64_t;
}// namespace c_interface

// One cycle at `now` [s]. `stopped`: 0, or the emergency stop is latched. The contract in assured-estimate_monitor.ads
// states what it gives, and GNATprove proves it for any bits of the arguments.
inline auto estimate_monitor_step(const MonitorState& last,
  const Estimate& estimate,
  double now,
  std::uint64_t stopped) noexcept -> MonitorDecision
{
  const auto raw_estimate = std::bit_cast<c_interface::RawEstimate>(estimate);
  MonitorDecision decision;
  c_interface::assured_estimate_monitor_step(
    &last, &raw_estimate, std::bit_cast<std::uint64_t>(now), stopped, &decision);
  return decision;
}

// Whether the vehicle does not know well enough where it is, from the status of its position and its standard deviation
// [m]. The contract is in the same file.
inline auto position_lost(bool was_lost, std::uint64_t status, double deviation, double slowing, double most) noexcept
  -> bool
{
  return c_interface::assured_position_lost(was_lost ? std::uint64_t{ 1 } : std::uint64_t{ 0 },
           status,
           std::bit_cast<std::uint64_t>(deviation),
           std::bit_cast<std::uint64_t>(slowing),
           std::bit_cast<std::uint64_t>(most))
         != 0;
}

}// namespace assured
