#pragma once

#include "control/chassis.hpp"

namespace sim {

// [rad, rad/s] The pitch and roll of the body against the ground under it, with the axes of base_link (pitch positive
// nose down, roll positive left side up), and their rates.
struct BodyTilt
{
  double pitch{};
  double roll{};
  double pitch_rate{};
  double roll_rate{};
};

// The pitch and roll of the body on its suspension, as a second-order response to the acceleration of the vehicle
// (see control::SuspensionResponse). It moves only the simulation's sensors.
class BodyAttitude
{
public:
  explicit BodyAttitude(const control::SuspensionResponse& response) : response_{ response } {}

  // The tilt after `dt` [s] of `longitudinal_acceleration` and `lateral_acceleration` [m/s²].
  auto update(double longitudinal_acceleration, double lateral_acceleration, double dt) -> BodyTilt;

  void reset() { tilt_ = {}; }

private:
  control::SuspensionResponse response_;
  BodyTilt tilt_{};
};

}// namespace sim
