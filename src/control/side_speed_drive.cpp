#include "control/side_speed_drive.hpp"

#include <algorithm>
#include <cmath>

namespace control {

namespace {
  // [m/s²] The net acceleration of the first step of the plan. For a plan at rest it is that of the brakes: the plan
  // has no speed to lose, but the sides can still turn.
  auto planned_net_acceleration(const DriveRequest& request) -> double
  {
    const auto& states = request.output.predicted_states;
    if (states.size() < 2 or request.plan_step <= 0.0) { return request.output.command.acceleration; }
    const double planned = (states[1].speed - states[0].speed) / request.plan_step;
    constexpr double at_rest{ 1e-3 };// [m/s]
    const bool rests = std::abs(states[0].speed) < at_rest and std::abs(states[1].speed) < at_rest;
    return rests ? std::min(planned, request.output.command.acceleration) : planned;
  }
}// namespace

auto SideSpeedDrive::command(const DriveRequest& request) -> SideDriveCommand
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
