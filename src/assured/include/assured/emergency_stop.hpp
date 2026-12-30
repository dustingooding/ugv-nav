#pragma once

#include <bit>
#include <cstdint>

namespace assured {

// The latch of the emergency stop and the gear.
struct StopState
{
  std::uint64_t gear{};// 1 Drive, all others Park
  std::uint64_t latched{};// 0, or the emergency stop is latched
  std::uint64_t cause{};// control::EmergencyStopCause, while it is latched
  std::uint64_t failing{};// 1, or the last solve was usable
  std::uint64_t failing_since{};// [s] the raw bits of a double

  auto operator==(const StopState&) const -> bool = default;
};

namespace c_interface {
extern "C" void assured_emergency_stop_engage(const StopState* last, std::uint64_t cause, StopState* next) noexcept;
extern "C" void assured_emergency_stop_release(const StopState* last, StopState* next) noexcept;
extern "C" void assured_emergency_stop_request_gear(const StopState* last, std::uint64_t gear, StopState* next) noexcept;
extern "C" void assured_emergency_stop_report_solve(const StopState* last,
  std::uint64_t measured_at,
  std::uint64_t usable,
  std::uint64_t failure_time,
  StopState* next) noexcept;
}// namespace c_interface

// The contracts in assured-emergency_stop.ads state what these give, and GNATprove proves them for any bits of the
// arguments. Only the release ends the emergency stop.
inline auto engage_stop(const StopState& last, std::uint64_t cause) noexcept -> StopState
{
  StopState next;
  c_interface::assured_emergency_stop_engage(&last, cause, &next);
  return next;
}

inline auto release_stop(const StopState& last) noexcept -> StopState
{
  StopState next;
  c_interface::assured_emergency_stop_release(&last, &next);
  return next;
}

inline auto request_gear(const StopState& last, std::uint64_t gear) noexcept -> StopState
{
  StopState next;
  c_interface::assured_emergency_stop_request_gear(&last, gear, &next);
  return next;
}

// `measured_at` and `failure_time` in seconds.
inline auto report_solve(const StopState& last, double measured_at, bool usable, double failure_time) noexcept -> StopState
{
  StopState next;
  c_interface::assured_emergency_stop_report_solve(&last,
    std::bit_cast<std::uint64_t>(measured_at),
    usable ? std::uint64_t{ 1 } : std::uint64_t{ 0 },
    std::bit_cast<std::uint64_t>(failure_time),
    &next);
  return next;
}

}// namespace assured
