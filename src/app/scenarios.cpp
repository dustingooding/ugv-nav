#include "app/scenarios.hpp"

#include <algorithm>

namespace app {

using control::Path;
using control::PathClosure;
using control::VehicleState;

auto find_scenario(const std::vector<Scenario>& scenarios, std::string_view name) -> const Scenario*
{
  const auto found = std::ranges::find(scenarios, name, &Scenario::name);
  return found == scenarios.end() ? nullptr : &*found;
}

auto start_pose(const Scenario& scenario) -> VehicleState
{
  const auto start = Path::through_waypoints(scenario.waypoints, scenario.closure).sample(0.0);
  return VehicleState{ .x = start.x, .y = start.y, .yaw = start.yaw, .speed = 0.0 };
}

}// namespace app
