#pragma once

#include <string>
#include <string_view>
#include <vector>

#include "control/path.hpp"
#include "control/vehicle_state.hpp"

namespace app {

using control::PathClosure;
using control::VehicleState;
using control::Waypoint;

struct Scenario
{
  std::string name;
  std::string description;
  std::vector<Waypoint> waypoints;
  PathClosure closure{ PathClosure::open };
};

// The scenario of that name, or null.
auto find_scenario(const std::vector<Scenario>& scenarios, std::string_view name) -> const Scenario*;

// Rest pose on the first waypoint, aligned with the path tangent there.
auto start_pose(const Scenario& scenario) -> VehicleState;

}// namespace app
