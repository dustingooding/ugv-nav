#pragma once

#include "control/sensor_spec.hpp"

namespace control {

// One solution of a GNSS receiver: the position and the velocity of its antenna in the map frame, the kind of fix, the
// standard deviations that the receiver states, and the time of the solution on the receiver's clock.
struct GnssReading
{
  double x{};// [m] east
  double y{};// [m] north
  double velocity_east{};// [m/s]
  double velocity_north{};// [m/s]
  GnssFix fix{ GnssFix::code_only };
  double position_deviation{};// [m] of each horizontal axis
  double velocity_deviation{};// [m/s] of each horizontal axis
  double stamp{};// [s]
};

}// namespace control
