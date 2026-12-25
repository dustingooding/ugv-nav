#pragma once

#include <concepts>
#include <optional>
#include <vector>

#include "control/guidance_runner.hpp"
#include "control/reference.hpp"
#include "control/speed_profile.hpp"
#include "control/vehicle_state.hpp"

namespace planning {

// What a route supervisor needs of the control side of a vehicle: what it knows of itself, and how it takes a route.
// control::ControlRuntime has it, so a vehicle needs no adapter. The simulation has it too.
template<typename Side>
concept ControlSide = requires(Side& side,
  const Side& known,
  control::Course course,
  const std::vector<control::Waypoint>& waypoints,
  std::optional<double> distance) {
  { known.guidance() } -> std::convertible_to<const control::GuidanceRunner&>;
  { known.measured_state() } -> std::convertible_to<control::VehicleState>;
  { known.speed_profile() } -> std::convertible_to<const control::SpeedProfileParams&>;
  { known.ground() } -> std::convertible_to<control::GroundEstimate>;
  side.follow_course(course);
  side.append_course(course, waypoints);
  side.wait_at(distance);
};

}// namespace planning
