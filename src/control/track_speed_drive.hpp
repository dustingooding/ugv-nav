#pragma once

#include <optional>

#include "control/drive_interface.hpp"
#include "control/track_drive_command.hpp"

namespace control {

struct TrackSpeedDriveParams
{
  // [m/s] The most that the speed setpoint can be ahead of or behind the measured ground speed. It limits the windup of
  // the setpoint while the tracks spin or lock, and thus how far they spin or lock.
  double slip_lead{ 1.0 };
};

// The drive interface of a skid-steer, whose tracks hold a speed. Each control cycle it moves its speed setpoint by
// the net acceleration of the first step of the plan, which includes the road load that the controller estimates. A
// setpoint ahead of the ground speed gives the tracks the slip that their force needs. The setpoint stays within
// `slip_lead` of the measured ground speed, and at or above zero. The command asks the drive to reach the setpoint
// in one control period.
class TrackSpeedDrive
{
public:
  using Command = TrackDriveCommand;

  explicit TrackSpeedDrive(TrackSpeedDriveParams params) : params_{ params } {}

  auto command(const DriveRequest& request) -> TrackDriveCommand;
  void reset() { setpoint_.reset(); }
  [[nodiscard]] auto params() const -> const TrackSpeedDriveParams& { return params_; }
  void set_params(const TrackSpeedDriveParams& params) { params_ = params; }

private:
  TrackSpeedDriveParams params_;
  std::optional<double> setpoint_;
};

static_assert(DriveInterface<TrackSpeedDrive>);

}// namespace control
