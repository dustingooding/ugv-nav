#pragma once

#include <optional>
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

auto scenarios() -> const std::vector<Scenario>&;
auto find_scenario(std::string_view name) -> std::optional<Scenario>;

// Rest pose on the first waypoint, aligned with the path tangent there.
auto start_pose(const Scenario& scenario) -> VehicleState;

}// namespace app
