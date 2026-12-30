#include "direct_gate_reference.hpp"

#include <algorithm>
#include <cmath>
#include <optional>

using control::are_usable;
using control::DirectGateInput;
using control::DirectGateLimits;
using control::DirectGateState;
using control::EstimateStatus;
using control::GateMode;

namespace {
constexpr double largest_magnitude{ 1.0e6 };// of a limit and of a value of the state
constexpr double largest_time{ 1.0e12 };// [s]
constexpr double fallback_braking{ 5.0 };// [m/s²] without usable limits

auto is_signed_magnitude(double value) -> bool { return std::isfinite(value) and std::abs(value) <= largest_magnitude; }

auto is_magnitude(double value) -> bool { return is_signed_magnitude(value) and value >= 0.0; }

auto is_time(double value) -> bool { return std::isfinite(value) and std::abs(value) <= largest_time; }

auto is_sound(const DirectGateState& state) -> bool
{
  return state.mode == GateMode::waiting
         or (is_signed_magnitude(state.command.acceleration) and is_signed_magnitude(state.command.turn)
             and is_magnitude(state.planned_speed) and is_magnitude(state.least_braking));
}

auto is_recent(double time, double now, double timeout) -> bool
{
  return is_time(now) and is_time(time) and now - time >= 0.0 and now - time <= timeout;
}

auto is_valid(const DirectGateInput& input, const DirectGateLimits& limits) -> bool
{
  return std::isfinite(input.command.acceleration) and std::isfinite(input.command.turn)
         and is_recent(input.command_time, input.now, limits.timeout);
}

auto known_speed(const DirectGateInput& input, const DirectGateLimits& limits) -> std::optional<double>
{
  const auto status = input.speed.status;
  const bool usable = status == EstimateStatus::initializing or status == EstimateStatus::aligned
                      or status == EstimateStatus::dead_reckoning;
  if (not usable or not is_signed_magnitude(input.speed.value)
      or not is_recent(input.speed.valid_at, input.now, limits.timeout)) {
    return std::nullopt;
  }
  return std::abs(input.speed.value);
}

// The stop for limits or a state that say nothing about how to stop, and for a first command that is not valid.
auto brake_fully(const DirectGateInput& input, double braking) -> DirectGateState
{
  return { .command = { .acceleration = -braking, .turn = 0.0 },
    .least_braking = braking,
    .time = is_time(input.now) ? input.now : 0.0,
    .mode = GateMode::stopping };
}
}// namespace

auto reference_direct_gate_step(const DirectGateState& last,
  const DirectGateInput& input,
  const DirectGateLimits& limits) -> DirectGateState
{
  if (not are_usable(limits)) { return brake_fully(input, fallback_braking); }
  if (not is_sound(last)) { return brake_fully(input, limits.most_braking); }

  const bool valid = is_valid(input, limits);
  const auto speed = known_speed(input, limits);
  const double wanted = valid ? std::clamp(input.command.acceleration, -limits.most_braking, limits.most_drive) : 0.0;
  if (last.mode == GateMode::waiting) {
    if (not valid) { return brake_fully(input, limits.most_braking); }
    return { .command = { .acceleration = wanted,
               .turn = std::clamp(input.command.turn, -limits.most_turn, limits.most_turn) },
      .planned_speed = speed.value_or(0.0),
      .time = input.now,
      .mode = GateMode::passing };
  }

  const bool clock_moves = is_time(input.now) and is_time(last.time) and input.now > last.time;
  const double elapsed = clock_moves ? std::min(input.now - last.time, limits.timeout) : limits.period;
  const auto limited_turn = [&](double turn) {
    const double most_change = limits.most_turn_rate * elapsed;
    const double reachable = std::clamp(turn, last.command.turn - most_change, last.command.turn + most_change);
    return std::clamp(reachable, -limits.most_turn, limits.most_turn);
  };

  const bool stands = last.planned_speed == 0.0 and speed and *speed <= limits.rest_speed;
  if (valid and clock_moves and (last.mode == GateMode::passing or (input.release and stands))) {
    const double carried = std::min(last.planned_speed + std::max(wanted, 0.0) * elapsed, largest_magnitude);
    return { .command = { .acceleration = wanted, .turn = limited_turn(input.command.turn) },
      .planned_speed = speed.value_or(carried),
      .time = input.now,
      .mode = GateMode::passing };
  }

  const double planned = std::max(0.0, last.planned_speed - limits.stop_deceleration * elapsed);
  const double braking_before = last.mode == GateMode::passing ? -last.command.acceleration : last.least_braking;
  const double least = std::min(std::max(limits.stop_deceleration, braking_before), limits.most_braking);
  const double above = speed ? std::max(0.0, *speed - planned - limits.speed_allowance) : 0.0;
  const double needed =
    planned == 0.0 ? limits.most_braking : std::min(least + limits.speed_gain * above, limits.most_braking);
  const double kept_time = is_time(last.time) ? last.time : 0.0;
  return { .command = { .acceleration = valid ? std::min(-needed, wanted) : -needed, .turn = limited_turn(0.0) },
    .planned_speed = planned,
    .least_braking = least,
    .time = is_time(input.now) ? input.now : kept_time,
    .mode = GateMode::stopping };
}
