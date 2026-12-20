#pragma once

namespace control {

// What a skid-steer side drive takes, as a speed loop: the speed of the body that the sides hold, the rate at which
// the drive moves its setpoint to that speed, and the yaw rate that the side speed difference asks for. A rate of zero
// moves the setpoint to the speed at once.
struct SideDriveCommand
{
  double speed{};// [m/s]
  double acceleration{};// [m/s²]
  double yaw_rate{};// [rad/s]
};

// [m/s²] The drive of each side, per unit mass of the vehicle: the force that its motor passes to the ground (positive
// forward), as the torque sensor of the motor reads it.
struct SideDrives
{
  double left{};
  double right{};
};

}// namespace control
