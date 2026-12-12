#include "control/guided_drive.hpp"

#include "control/angles.hpp"

namespace control {

auto GuidedDrive::command(const DriveRequest& request) const -> GuidedCommand
{
  const auto& states = request.output.predicted_states;
  if (states.size() < 2 or request.plan_step <= 0.0) {
    return { .speed = request.measured.speed + request.output.command.acceleration * request.period, .yaw_rate = 0.0 };
  }
  return { .speed = states[1].speed, .yaw_rate = wrap_angle(states[1].yaw - states[0].yaw) / request.plan_step };
}

}// namespace control
