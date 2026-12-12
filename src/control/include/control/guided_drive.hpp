#pragma once

#include "control/drive_interface.hpp"

namespace control {

// The setpoints that an autopilot in its guided mode takes: a ground speed and a yaw rate. The autopilot closes its own
// speed and yaw-rate loops on the throttle and the steering.
struct GuidedCommand
{
  double speed{};// [m/s]
  double yaw_rate{};// [rad/s] positive to the left
};

// The drive interface of a vehicle behind an autopilot in guided mode. It asks for the speed that the plan reaches at
// the end of its first step, and for the mean yaw rate of that step. Without a plan, it asks for the measured speed
// moved by the commanded acceleration over one control period, and for no turn.
class GuidedDrive
{
public:
  using Command = GuidedCommand;

  [[nodiscard]] auto command(const DriveRequest& request) const -> GuidedCommand;
  void reset() {}
};

static_assert(DriveInterface<GuidedDrive>);

}// namespace control
