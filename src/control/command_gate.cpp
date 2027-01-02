#include "control/command_gate.hpp"

#include <cmath>
#include <stdexcept>

#include "assured/command_gate.hpp"

namespace control {

namespace {
  constexpr double largest_magnitude{ 1.0e6 };// of a limit and of a value of the state

  auto is_magnitude(double value) -> bool { return std::isfinite(value) and value >= 0.0 and value <= largest_magnitude; }
}// namespace

auto are_usable(const CommandGateLimits& limits) -> bool
{
  return is_magnitude(limits.most_speed) and is_magnitude(limits.most_reverse_speed) and is_magnitude(limits.most_yaw_rate)
         and is_magnitude(limits.most_yaw_acceleration) and is_magnitude(limits.stop_deceleration)
         and is_magnitude(limits.command_timeout) and is_magnitude(limits.period) and limits.stop_deceleration > 0.0
         and limits.command_timeout > 0.0 and limits.period > 0.0;
}

auto gate_step(const GateState& last, const GateInput& input, const CommandGateLimits& limits) -> GateState
{
  const auto next = assured::command_gate_step({ .speed = last.command.speed,
                                                 .yaw_rate = last.command.yaw_rate,
                                                 .time = last.time,
                                                 .mode = static_cast<std::uint64_t>(last.mode) },
    { .speed = input.command.speed,
      .yaw_rate = input.command.yaw_rate,
      .command_time = input.command_time,
      .now = input.now,
      .release = input.release ? std::uint64_t{ 1 } : std::uint64_t{ 0 } },
    { .most_speed = limits.most_speed,
      .most_reverse_speed = limits.most_reverse_speed,
      .most_yaw_rate = limits.most_yaw_rate,
      .most_yaw_acceleration = limits.most_yaw_acceleration,
      .stop_deceleration = limits.stop_deceleration,
      .command_timeout = limits.command_timeout,
      .period = limits.period });
  return { .command = { .speed = next.speed, .yaw_rate = next.yaw_rate },
    .time = next.time,
    .mode = static_cast<GateMode>(next.mode) };
}

namespace {
  auto checked(const CommandGateLimits& limits) -> const CommandGateLimits&
  {
    if (not are_usable(limits)) { throw std::invalid_argument("the limits of the command gate are not usable"); }
    return limits;
  }
}// namespace

CommandGate::CommandGate(const CommandGateLimits& limits) : limits_{ checked(limits) } {}

void CommandGate::set_limits(const CommandGateLimits& limits) { limits_ = checked(limits); }

void CommandGate::set_travel_direction(TravelDirection direction) { direction_ = direction; }

auto CommandGate::limits_of_direction() const -> CommandGateLimits
{
  auto limits = limits_;
  (direction_ == TravelDirection::forward ? limits.most_reverse_speed : limits.most_speed) = 0.0;
  return limits;
}

void CommandGate::take(const GuidedCommand& command, double time)
{
  newest_ = TimedCommand{ .command = command, .time = time };
}

auto CommandGate::update(double now) -> std::optional<GuidedCommand>
{
  if (not newest_) { return std::nullopt; }
  state_ = gate_step(state_,
    { .command = newest_->command, .command_time = newest_->time, .now = now, .release = release_ },
    limits_of_direction());
  release_ = false;
  return state_.command;
}

void CommandGate::reset()
{
  state_ = {};
  newest_.reset();
  release_ = false;
}

}// namespace control
