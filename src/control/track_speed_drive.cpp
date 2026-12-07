#include "control/track_speed_drive.hpp"

#include <algorithm>

namespace control {

namespace {
  // [m/s²] The net acceleration of the first step of the plan.
  auto planned_net_acceleration(const DriveRequest& request) -> double
  {
    const auto& states = request.output.predicted_states;
    if (states.size() < 2 or request.plan_step <= 0.0) { return request.output.command.acceleration; }
    return (states[1].speed - states[0].speed) / request.plan_step;
  }
}// namespace

auto TrackSpeedDrive::command(const DriveRequest& request) -> TrackDriveCommand
{
  const double ground_speed = request.measured.speed;
  const double previous = setpoint_.value_or(ground_speed);
  const double moved = previous + planned_net_acceleration(request) * request.period;
  const double setpoint = std::max(
    0.0, std::clamp(moved, ground_speed - params_.slip_lead, ground_speed + params_.slip_lead));
  setpoint_ = setpoint;
  const double rate = request.period > 0.0 ? (setpoint - previous) / request.period : 0.0;
  return { .speed = setpoint, .acceleration = rate, .yaw_rate = request.output.command.turn };
}

}// namespace control
