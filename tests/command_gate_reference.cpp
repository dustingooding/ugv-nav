#include "command_gate_reference.hpp"

#include <algorithm>
#include <cmath>

using control::are_usable;
using control::CommandGateLimits;
using control::GateInput;
using control::GateMode;
using control::GateState;

namespace {
constexpr double largest_magnitude{ 1.0e6 };// of a limit and of a value of the state
constexpr double largest_time{ 1.0e12 };// [s]
constexpr double crawl_speed{ 0.001 };// [m/s] at or below it, the stop turns to no yaw rate

auto is_magnitude(double value) -> bool { return std::isfinite(value) and value >= 0.0 and value <= largest_magnitude; }

auto is_time(double value) -> bool { return std::isfinite(value) and std::abs(value) <= largest_time; }

auto is_sound(const GateState& state) -> bool
{
  return state.mode == GateMode::waiting
         or (is_magnitude(std::abs(state.command.speed)) and is_magnitude(std::abs(state.command.yaw_rate)));
}

auto is_valid(const GateInput& input, const CommandGateLimits& limits) -> bool
{
  if (not std::isfinite(input.command.speed) or not std::isfinite(input.command.yaw_rate)) { return false; }
  if (not is_time(input.now) or not is_time(input.command_time)) { return false; }
  const double age = input.now - input.command_time;
  return age >= 0.0 and age <= limits.command_timeout;
}

// The stop for limits or a state that say nothing about how to stop.
auto stop_at_once(const GateInput& input) -> GateState
{
  return { .time = is_time(input.now) ? input.now : 0.0, .mode = GateMode::stopping };
}
}// namespace

auto reference_gate_step(const GateState& last, const GateInput& input, const CommandGateLimits& limits) -> GateState
{
  if (not are_usable(limits) or not is_sound(last)) { return stop_at_once(input); }

  const bool valid = is_valid(input, limits);
  if (last.mode == GateMode::waiting) {
    if (not valid) { return stop_at_once(input); }
    return { .command = { .speed = std::clamp(input.command.speed, -limits.most_reverse_speed, limits.most_speed),
               .yaw_rate = std::clamp(input.command.yaw_rate, -limits.most_yaw_rate, limits.most_yaw_rate) },
      .time = input.now,
      .mode = GateMode::passing };
  }

  // No command crosses zero in one step.
  const double lowest = last.command.speed > 0.0 ? 0.0 : -limits.most_reverse_speed;
  const double highest = last.command.speed < 0.0 ? 0.0 : limits.most_speed;
  const double wanted_speed = valid ? std::clamp(input.command.speed, lowest, highest) : 0.0;

  const bool clock_moves = is_time(input.now) and is_time(last.time) and input.now > last.time;
  const double elapsed = clock_moves ? std::min(input.now - last.time, limits.command_timeout) : limits.period;
  const auto limited_yaw_rate = [&](double wanted) {
    const double most_change = limits.most_yaw_acceleration * elapsed;
    const double reachable =
      std::clamp(wanted, last.command.yaw_rate - most_change, last.command.yaw_rate + most_change);
    return std::clamp(reachable, -limits.most_yaw_rate, limits.most_yaw_rate);
  };

  const bool may_drive = last.mode == GateMode::passing or (last.command.speed == 0.0 and input.release);
  if (valid and clock_moves and may_drive) {
    return { .command = { .speed = wanted_speed, .yaw_rate = limited_yaw_rate(input.command.yaw_rate) },
      .time = input.now,
      .mode = GateMode::passing };
  }

  // The stop has the direction of the last command.
  const double direction = last.command.speed < 0.0 ? -1.0 : 1.0;
  const double last_speed = std::abs(last.command.speed);
  const double most_speed = direction < 0.0 ? limits.most_reverse_speed : limits.most_speed;
  const double ramp = std::max(0.0, std::min(last_speed, most_speed) - limits.stop_deceleration * elapsed);
  const double wanted = valid ? std::max(0.0, direction * input.command.speed) : 0.0;
  const double speed = valid and clock_moves ? std::min(ramp, wanted) : ramp;
  const double same_curvature = last_speed > crawl_speed ? last.command.yaw_rate * (speed / last_speed) : 0.0;
  const double kept_time = is_time(last.time) ? last.time : 0.0;
  return { .command = { .speed = direction * speed, .yaw_rate = limited_yaw_rate(same_curvature) },
    .time = is_time(input.now) ? input.now : kept_time,
    .mode = GateMode::stopping };
}
