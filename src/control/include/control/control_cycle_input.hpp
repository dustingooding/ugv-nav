#pragma once

#include <optional>

#include "control/side_drive_command.hpp"
#include "control/state_estimate.hpp"

namespace control {

// [m/s²] Drive that the driven wheels or sides apply, as force per unit vehicle mass (positive forward), and its
// tolerance. The vehicle interface gives its best source: a torque sensor, motor current, or the torque estimate of the
// engine on CAN. Each source has its own tolerance. A vehicle on sides with a motor for each side also reads the
// drive of each side. Then `value` is their sum.
struct DriveMeasurement
{
  double value{};
  double tolerance{};
  std::optional<SideDrives> sides{};
  double measured_at{};// [s]
};

// What the control side knows at one control cycle: the times, the state estimate and the readings of the sensors.
struct ControlCycleInput
{
  double time{};// [s] the time of this cycle
  double elapsed{};// [s] since the last cycle that gave a command
  StateEstimate estimate{};// with no estimate yet, each status is invalid
  std::optional<ImuReading> imu{};
  std::optional<Reading> turn{};// position of the turn actuator (steering angle, or the yaw rate from the side speeds)
  std::optional<Reading> wheel_speed{};// [m/s] of the driven wheels or sides
  std::optional<DriveMeasurement> drive{};
};

}// namespace control
