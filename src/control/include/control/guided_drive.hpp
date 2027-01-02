#pragma once

#include "control/drive_interface.hpp"

namespace control {

// The setpoints that an autopilot in its guided mode takes: a ground speed and a yaw rate. The autopilot closes its own
// speed and yaw-rate loops on the throttle and the steering.
struct GuidedCommand
{
  double speed{};// [m/s]
  double yaw_rate{};// [rad/s] positive to the left

  auto operator==(const GuidedCommand&) const -> bool = default;
};

struct GuidedDriveParams
{
  // [s] How far ahead along the plan the speed setpoint is. A speed loop with proportional gain P (throttle per m/s)
  // and full-throttle acceleration A gives the planned acceleration a when its error is a / (P·A), so a lead of
  // 1 / (P·A) makes it follow the plan. Not shorter than one plan step.
  double speed_lead{ 0.1 };
  // [s] How far ahead along the plan the yaw-rate setpoint is: the mean yaw rate of the step of the plan that holds
  // this time. A lead of the steering lag turns the wheels in time for the plan. Zero takes the first step.
  double yaw_rate_lead{ 0.0 };

  auto operator==(const GuidedDriveParams&) const -> bool = default;
};

// The drive interface of a vehicle behind an autopilot in guided mode. It asks for the speed that the plan reaches one
// speed lead ahead, and for the yaw rate of the plan one yaw-rate lead ahead. Without a plan, it asks for the measured
// speed moved by the commanded acceleration over one control period, and for no turn. The speed is along the
// travel, and never below zero: an autopilot takes a negative speed as a command to drive backward. In reverse,
// ControlRuntime gives it its negative sign (see travel_frame.hpp).
class GuidedDrive
{
public:
  using Command = GuidedCommand;

  GuidedDrive() = default;
  explicit GuidedDrive(GuidedDriveParams params) : params_{ params } {}

  [[nodiscard]] auto command(const DriveRequest& request) const -> GuidedCommand;
  void reset() {}
  [[nodiscard]] auto params() const -> const GuidedDriveParams& { return params_; }
  void set_params(const GuidedDriveParams& params) { params_ = params; }

private:
  GuidedDriveParams params_{};
};

static_assert(DriveInterface<GuidedDrive>);

}// namespace control
