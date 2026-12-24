#include "control/motion_state.hpp"

#include <algorithm>
#include <tuple>

namespace control {

namespace {
  auto rank(const StopRequest& stop) -> std::tuple<bool, StopCause>
  {
    return { stop.kind != StopKind::urgent, stop.cause };
  }

  auto at_place(const StopRequest& stop, const MotionInput& input) -> bool
  {
    return not stop.place or *stop.place - input.position <= input.place_tolerance;
  }

  auto holds(const MotionState& now, const StopRequest& stop, const MotionInput& input) -> bool
  {
    switch (stop.cause) {
    case StopCause::arrival:
    case StopCause::no_command: return true;
    case StopCause::planned_stop: return input.at_rest and at_place(stop, input);
    case StopCause::near_block: return input.at_rest;
    case StopCause::emergency:
    case StopCause::zone_breach:
    case StopCause::park:
    case StopCause::position_lost: break;
    }
    return input.at_rest or std::holds_alternative<Holding>(now);
  }
}// namespace

auto resolve_stops(std::span<const StopRequest> requests) -> std::optional<StopRequest>
{
  if (requests.empty()) { return std::nullopt; }
  auto stop = *std::ranges::min_element(requests, {}, rank);
  if (stop.kind == StopKind::urgent) {
    stop.place.reset();
    return stop;
  }
  for (const auto& other : requests) {
    if (other.way == stop.way and other.place) {
      stop.place = std::min(*other.place, stop.place.value_or(*other.place));
    }
  }
  return stop;
}

auto next_motion(const MotionState& now, const std::optional<StopRequest>& stop, const MotionInput& input)
  -> MotionState
{
  if (not stop) { return Driving{}; }
  if (not holds(now, *stop, input)) { return Stopping{ *stop }; }
  const auto* hold = std::get_if<Holding>(&now);
  return Holding{ .cause = stop->cause, .yaw = hold ? hold->yaw : input.yaw };
}

}// namespace control
