#pragma once

#include <bit>
#include <cstdint>

#include "assured/estimates.hpp"

namespace assured {

// What the switch between two estimates remembers.
struct SwitchState
{
  Freshness filter{};
  Freshness backup{};
  std::uint64_t uses_backup{};// 1, or the filter is in use
  std::uint64_t has_given{};// 1 once the control side got a usable estimate
  std::uint64_t gives{};// 1 when it gets a usable one in this cycle

  auto operator==(const SwitchState&) const -> bool = default;
};

struct SwitchLimits
{
  double silence{};// [s]
  double rest_speed{};// [m/s]
};

namespace c_interface {
struct RawSwitchLimits
{
  std::uint64_t silence, rest_speed;
};
extern "C" void assured_estimate_switch_step(const SwitchState* last,
  const RawEstimate* filter,
  const RawEstimate* backup,
  std::uint64_t now,
  const RawSwitchLimits* limits,
  SwitchState* next) noexcept;
}// namespace c_interface

// One cycle of the switch at `now` [s]. The contract in assured-estimate_switch.ads states what it gives, and GNATprove
// proves it for any bits of the arguments.
inline auto estimate_switch_step(const SwitchState& last,
  const Estimate& filter,
  const Estimate& backup,
  double now,
  const SwitchLimits& limits) noexcept -> SwitchState
{
  const auto raw_filter = std::bit_cast<c_interface::RawEstimate>(filter);
  const auto raw_backup = std::bit_cast<c_interface::RawEstimate>(backup);
  const auto raw_limits = std::bit_cast<c_interface::RawSwitchLimits>(limits);
  SwitchState next;
  c_interface::assured_estimate_switch_step(
    &last, &raw_filter, &raw_backup, std::bit_cast<std::uint64_t>(now), &raw_limits, &next);
  return next;
}

}// namespace assured
