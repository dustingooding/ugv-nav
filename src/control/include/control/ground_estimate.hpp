#pragma once

#include <optional>

#include "control/disturbance_estimator.hpp"
#include "control/grip_estimator.hpp"

namespace control {

// What the vehicle measured of the ground in one control cycle.
struct GroundReadings
{
  std::optional<GripReading> grip{};
  std::optional<ResistanceReading> resistance{};
};

// What the vehicle learned of the ground under it, from its own sensors. The guidance and the controller plan with it.
struct GroundEstimate
{
  std::optional<double> grip{};// [m/s²] the radius of the friction circle. Empty when the vehicle does not learn it.
  double resistance{};// [m/s²] the deceleration beyond the prediction model. Negative: less than the model gives.
  double turn_response{ 1.0 };// the fraction of the commanded yaw rate that the body turns
  bool sliding{};// the tires pass all the grip that the ground gives
  GroundReadings readings{};
};

}// namespace control
