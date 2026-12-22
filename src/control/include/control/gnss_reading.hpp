#pragma once

#include <optional>

#include "control/sensor_spec.hpp"

namespace control {

// The vertical part of a GNSS solution, which is less exact than the horizontal part.
struct GnssVertical
{
  double z{};// [m] up
  double velocity_up{};// [m/s]
  double position_deviation{};// [m]
  double velocity_deviation{};// [m/s]
};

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
  std::optional<GnssVertical> vertical{};// empty when the source gives none
};

}// namespace control
