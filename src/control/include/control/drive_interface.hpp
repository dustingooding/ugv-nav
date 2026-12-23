#pragma once

#include <concepts>

#include "control/tracking_controller.hpp"
#include "control/vehicle_state.hpp"

namespace control {

// What the drive interface knows at each control cycle: the output of the controller, the measured state, the time
// step of the plan and the control period.
struct DriveRequest
{
  const ControllerOutput& output;
  VehicleState measured;
  double plan_step{};// [s]
  double period{};// [s]
};

// Turns the output of the controller into the command that the drive of the vehicle takes. It runs at the control
// rate, on the controller side.
template<typename Drive>
concept DriveInterface = requires(Drive drive, const DriveRequest& request) {
  typename Drive::Command;
  { drive.command(request) } -> std::same_as<typename Drive::Command>;
  drive.reset();
};

// A drive that holds a commanded speed, so its command has a speed setpoint.
template<typename Drive>
concept HoldsSpeed = DriveInterface<Drive> and requires(const typename Drive::Command& command) {
  { command.speed } -> std::convertible_to<double>;
};

// A drive that takes the controller command as it is.
struct DirectDrive
{
  using Command = ControlInput;

  [[nodiscard]] auto command(const DriveRequest& request) const -> ControlInput { return request.output.command; }
  void reset() {}
};

static_assert(DriveInterface<DirectDrive>);
static_assert(not HoldsSpeed<DirectDrive>);

}// namespace control
