#pragma once

#include <algorithm>

#include "control/drive_command.hpp"
#include "control/vehicle_state.hpp"

namespace sim {

using control::sign_of;
using control::TravelDirection;

// [m/s] Speeds along the nose, negative backward.
struct SpeedRange
{
  double lowest{};
  double highest{};

  [[nodiscard]] auto nearest_to(double speed) const -> double { return std::clamp(speed, lowest, highest); }
};

// The gear that a vehicle is in, and its top speed in that gear.
struct TravelLimits
{
  TravelDirection direction{ TravelDirection::forward };
  double max_speed{};// [m/s] along the travel, positive

  // From rest to the top speed, along the travel.
  [[nodiscard]] constexpr auto speeds() const -> SpeedRange
  {
    return direction == TravelDirection::forward ? SpeedRange{ .lowest = 0.0, .highest = max_speed }
                                                 : SpeedRange{ .lowest = -max_speed, .highest = 0.0 };
  }
};

[[nodiscard]] constexpr auto travel_limits(const control::LongitudinalLimits& limits, TravelDirection direction)
  -> TravelLimits
{
  return { .direction = direction,
    .max_speed = direction == TravelDirection::forward ? limits.max_speed : limits.max_reverse_speed };
}

// The gear for a vehicle that starts at `speed` along the nose.
[[nodiscard]] constexpr auto moving_direction(double speed) -> TravelDirection
{
  return speed < 0.0 ? TravelDirection::reverse : TravelDirection::forward;
}

// The gear of a vehicle that is in `engaged` when its driver asks for `wanted`. The gear changes when the vehicle stands
// or already moves the way of the new gear. `speed` is along the nose.
[[nodiscard]] constexpr auto gear_after_request(TravelDirection engaged, TravelDirection wanted, double speed)
  -> TravelDirection
{
  constexpr double standing_speed = 0.01;// [m/s]
  const bool against_new_gear = sign_of(wanted) * speed < -standing_speed;
  return against_new_gear ? engaged : wanted;
}

}// namespace sim
