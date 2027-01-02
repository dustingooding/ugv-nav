#pragma once

#include <bit>
#include <cstdint>

namespace assured {

// The values of the command gate (see control/command_gate.hpp for their meaning). Each can hold any bits.
struct GateState
{
  double speed{};
  double yaw_rate{};
  double time{};
  std::uint64_t mode{};// 0 waiting, 1 passing, all others stopping
};

struct GateInput
{
  double speed{};
  double yaw_rate{};
  double command_time{};
  double now{};
  std::uint64_t release{};// 1 releases
};

struct GateLimits
{
  double most_speed{};
  double most_reverse_speed{};
  double most_yaw_rate{};
  double most_yaw_acceleration{};
  double stop_deceleration{};
  double command_timeout{};
  double period{};
};

namespace c_interface {
// The records of assured-command_gate.ads: a number goes in as its raw bits, and comes out as a double.
struct RawState
{
  std::uint64_t speed, yaw_rate, time, mode;
};
struct RawInput
{
  std::uint64_t speed, yaw_rate, command_time, now, release;
};
struct RawLimits
{
  std::uint64_t most_speed, most_reverse_speed, most_yaw_rate, most_yaw_acceleration, stop_deceleration, command_timeout,
    period;
};
extern "C" void assured_command_gate_step(const RawState* last,
  const RawInput* input,
  const RawLimits* limits,
  GateState* next) noexcept;
}// namespace c_interface

// One step of the command gate. The contract in assured-command_gate.ads states what it gives, and GNATprove proves it
// for any bits of the arguments.
inline auto command_gate_step(const GateState& last, const GateInput& input, const GateLimits& limits) noexcept
  -> GateState
{
  const auto raw_last = std::bit_cast<c_interface::RawState>(last);
  const auto raw_input = std::bit_cast<c_interface::RawInput>(input);
  const auto raw_limits = std::bit_cast<c_interface::RawLimits>(limits);
  GateState next;
  c_interface::assured_command_gate_step(&raw_last, &raw_input, &raw_limits, &next);
  return next;
}

}// namespace assured
