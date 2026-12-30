#pragma once

#include <bit>
#include <cstdint>

namespace assured {

// The values of the direct gate (see control/direct_gate.hpp for their meaning). Each can hold any bits.
struct DirectGateState
{
  double acceleration{};
  double turn{};
  double planned_speed{};
  double least_braking{};
  double time{};
  std::uint64_t mode{};// 0 waiting, 1 passing, all others stopping
};

struct DirectGateInput
{
  double acceleration{};
  double turn{};
  double command_time{};
  double speed{};
  double speed_time{};
  std::uint64_t speed_status{};// control::EstimateStatus
  double now{};
  std::uint64_t release{};// 1 releases
};

struct DirectGateLimits
{
  double most_drive{};
  double most_braking{};
  double most_turn{};
  double most_turn_rate{};
  double stop_deceleration{};
  double speed_allowance{};
  double speed_gain{};
  double rest_speed{};
  double timeout{};
  double period{};
};

namespace c_interface {
// The records of assured-direct_gate.ads: a number goes in as its raw bits, and comes out as a double.
struct RawDirectState
{
  std::uint64_t acceleration, turn, planned_speed, least_braking, time, mode;
};
struct RawDirectInput
{
  std::uint64_t acceleration, turn, command_time, speed, speed_time, speed_status, now, release;
};
struct RawDirectLimits
{
  std::uint64_t most_drive, most_braking, most_turn, most_turn_rate, stop_deceleration, speed_allowance, speed_gain,
    rest_speed, timeout, period;
};
extern "C" void assured_direct_gate_step(const RawDirectState* last,
  const RawDirectInput* input,
  const RawDirectLimits* limits,
  DirectGateState* next) noexcept;
}// namespace c_interface

// One step of the direct gate. The contract in assured-direct_gate.ads states what it gives, and GNATprove proves it for
// any bits of the arguments.
inline auto direct_gate_step(const DirectGateState& last,
  const DirectGateInput& input,
  const DirectGateLimits& limits) noexcept -> DirectGateState
{
  const auto raw_last = std::bit_cast<c_interface::RawDirectState>(last);
  const auto raw_input = std::bit_cast<c_interface::RawDirectInput>(input);
  const auto raw_limits = std::bit_cast<c_interface::RawDirectLimits>(limits);
  DirectGateState next;
  c_interface::assured_direct_gate_step(&raw_last, &raw_input, &raw_limits, &next);
  return next;
}

}// namespace assured
