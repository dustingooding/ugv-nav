#pragma once

#include "control/vehicle_state.hpp"

namespace control {

// The way that a vehicle moves along its body: toward its nose, or toward its tail.
enum class TravelDirection { forward, reverse };

// The sign of a speed along the nose for a vehicle that travels in `direction`.
[[nodiscard]] constexpr auto sign_of(TravelDirection direction) -> double
{
  return direction == TravelDirection::forward ? 1.0 : -1.0;
}

// What the pedals, the steering and the gear of a direct drive take.
struct DriveCommand
{
  double acceleration{};// [m/s²] along the travel: the motor (positive) or the brakes (negative)
  double turn{};// [rad] the steering angle of the front wheels, positive left in both directions
  TravelDirection direction{ TravelDirection::forward };// the gear

  auto operator==(const DriveCommand&) const -> bool = default;
};

[[nodiscard]] constexpr auto drive_command(const ControlInput& input, TravelDirection direction) -> DriveCommand
{
  return { .acceleration = input.acceleration, .turn = input.turn, .direction = direction };
}

}// namespace control
