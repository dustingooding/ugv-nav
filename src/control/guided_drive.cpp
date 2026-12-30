#include "control/guided_drive.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include "control/angles.hpp"

namespace control {

namespace {
  // The speed of the plan at `time` [s] after its first state, linear between its states, and the last speed past
  // its end.
  auto planned_speed_at(const std::vector<VehicleState>& states, double plan_step, double time) -> double
  {
    const double position = std::max(0.0, time / plan_step);
    const auto last = states.size() - 1;
    const auto before = std::min(static_cast<std::size_t>(std::floor(position)), last);
    if (before == last) { return states.back().speed; }
    const double fraction = position - static_cast<double>(before);
    return states[before].speed + fraction * (states[before + 1].speed - states[before].speed);
  }

  // The mean yaw rate of the step of the plan that holds `time` [s], or of the last step past its end.
  auto planned_yaw_rate_at(const std::vector<VehicleState>& states, double plan_step, double time) -> double
  {
    const auto last_step = states.size() - 2;
    const auto step = std::min(static_cast<std::size_t>(std::max(0.0, std::floor(time / plan_step))), last_step);
    return wrap_angle(states[step + 1].yaw - states[step].yaw) / plan_step;
  }
}// namespace

auto GuidedDrive::command(const DriveRequest& request) const -> GuidedCommand
{
  const auto& states = request.output.predicted_states;
  if (states.size() < 2 or request.plan_step <= 0.0) {
    const double speed = request.measured.speed + request.output.command.acceleration * request.period;
    return { .speed = std::max(0.0, speed), .yaw_rate = 0.0 };
  }
  const double speed_lead = std::max(params_.speed_lead, request.plan_step);
  return { .speed = std::max(0.0, planned_speed_at(states, request.plan_step, speed_lead)),
    .yaw_rate = planned_yaw_rate_at(states, request.plan_step, params_.yaw_rate_lead) };
}

}// namespace control
