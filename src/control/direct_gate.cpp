#include "control/direct_gate.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

#include "assured/direct_gate.hpp"

namespace control {

namespace {
  constexpr double largest_magnitude{ 1.0e6 };// of a limit and of a value of the state

  auto is_magnitude(double value) -> bool { return std::isfinite(value) and value >= 0.0 and value <= largest_magnitude; }

  auto checked(const DirectGateLimits& limits) -> const DirectGateLimits&
  {
    if (not are_usable(limits)) { throw std::invalid_argument("the limits of the direct gate are not usable"); }
    return limits;
  }
}// namespace

auto are_usable(const DirectGateLimits& limits) -> bool
{
  const std::array above_zero{
    limits.most_braking, limits.most_turn_rate, limits.stop_deceleration, limits.timeout, limits.period
  };
  const std::array others{
    limits.most_drive, limits.most_turn, limits.speed_allowance, limits.speed_gain, limits.rest_speed
  };
  return std::ranges::all_of(above_zero, [](double value) { return is_magnitude(value) and value > 0.0; })
         and std::ranges::all_of(others, is_magnitude);
}

auto speed_of(const StateEstimate& estimate) -> SpeedEstimate
{
  return { .value = estimate.state.speed, .valid_at = estimate.valid_at, .status = estimate.status.speed };
}

auto direct_gate_step(const DirectGateState& last, const DirectGateInput& input, const DirectGateLimits& limits)
  -> DirectGateState
{
  const auto next = assured::direct_gate_step({ .acceleration = last.command.acceleration,
                                                .turn = last.command.turn,
                                                .planned_speed = last.planned_speed,
                                                .least_braking = last.least_braking,
                                                .time = last.time,
                                                .mode = static_cast<std::uint64_t>(last.mode) },
    { .acceleration = input.command.acceleration,
      .turn = input.command.turn,
      .command_time = input.command_time,
      .speed = input.speed.value,
      .speed_time = input.speed.valid_at,
      .speed_status = static_cast<std::uint64_t>(input.speed.status),
      .now = input.now,
      .release = input.release ? std::uint64_t{ 1 } : std::uint64_t{ 0 } },
    { .most_drive = limits.most_drive,
      .most_braking = limits.most_braking,
      .most_turn = limits.most_turn,
      .most_turn_rate = limits.most_turn_rate,
      .stop_deceleration = limits.stop_deceleration,
      .speed_allowance = limits.speed_allowance,
      .speed_gain = limits.speed_gain,
      .rest_speed = limits.rest_speed,
      .timeout = limits.timeout,
      .period = limits.period });
  return { .command = { .acceleration = next.acceleration, .turn = next.turn },
    .planned_speed = next.planned_speed,
    .least_braking = next.least_braking,
    .time = next.time,
    .mode = static_cast<GateMode>(next.mode) };
}

DirectGate::DirectGate(const DirectGateLimits& limits) : limits_{ checked(limits) } {}

void DirectGate::set_limits(const DirectGateLimits& limits) { limits_ = checked(limits); }

void DirectGate::take(const DriveCommand& command, double time)
{
  newest_ = TimedCommand{ .command = command, .time = time };
}

auto DirectGate::update(double now) -> std::optional<DriveCommand>
{
  if (not newest_) { return std::nullopt; }
  state_ = direct_gate_step(state_,
    { .command = { .acceleration = newest_->command.acceleration, .turn = newest_->command.turn },
      .command_time = newest_->time,
      .speed = speed_,
      .now = now,
      .release = release_ },
    limits_);
  release_ = false;
  return drive_command(state_.command, newest_->command.direction);
}

void DirectGate::reset()
{
  state_ = {};
  newest_.reset();
  speed_ = {};
  release_ = false;
}

}// namespace control
