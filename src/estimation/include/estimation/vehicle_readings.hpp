#pragma once

namespace estimation {

// The vehicle stands still at `stamp` [s] on the local clock, within these standard deviations. A velocity deviation
// far below 0.01 m/s makes the filter state a position that is more certain than it is.
struct Standstill
{
  double velocity_deviation{};// [m/s] of each axis of base_link
  double turn_rate_deviation{};// [rad/s] of each axis
  double stamp{};
};

// The tires of the vehicle roll with no speed across base_link at `stamp` [s] on the local clock. The deviation states
// the side speed that the tires still have: more in a hard bend, and much more in a slide.
struct RollingStraight
{
  double lateral_deviation{};// [m/s]
  double stamp{};
};

// The driven wheels turn at `speed` along the vehicle at `stamp` [s] on the local clock. The deviation states the
// noise. It leaves out the scale error and the slip of the wheels, which the filter estimates.
struct WheelSpeed
{
  double speed{};// [m/s]
  double deviation{};// [m/s]
  double stamp{};
};

// The heading that a compass reads at `stamp` [s] on the local clock. The deviation leaves out the bias of the compass,
// which the filter estimates.
struct CompassReading
{
  double yaw{};// [rad]
  double deviation{};// [rad]
  double stamp{};
};

}// namespace estimation
