#include "app/scenarios.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace app {

using control::Path;
using control::PathClosure;
using control::VehicleState;
using control::Waypoint;

namespace {
  // All presets are closed loops on one footprint (core band x 0..100 m, y 0..40 m). Thus the terrain and surface
  // presets apply to all of them.
  auto figure_eight() -> std::vector<Waypoint>
  {
    std::vector<Waypoint> points;
    const int count = 16;
    for (int i = 0; i < count; ++i) {
      const double t = 2.0 * std::numbers::pi * i / count;
      points.push_back({ .x = 45.0 + 40.0 * std::sin(t), .y = 20.0 + 20.0 * std::sin(2.0 * t) });
    }
    return points;
  }

  // Alternating gates along the south run. A smooth curve closes the loop on the north.
  auto slalom() -> std::vector<Waypoint>
  {
    std::vector<Waypoint> points{ { -5.0, 0.0 } };
    for (int gate = 1; gate <= 5; ++gate) { points.push_back({ -5.0 + 20.0 * gate, gate % 2 == 0 ? -6.0 : 6.0 }); }
    points.push_back({ 105.0, 0.0 });
    points.push_back({ 110.0, 25.0 });
    points.push_back({ 55.0, 42.0 });
    points.push_back({ 0.0, 25.0 });
    return points;
  }
}// namespace

auto scenarios() -> const std::vector<Scenario>&
{
  static const std::vector<Scenario> all{
    { "s_curve",
      "Closed serpentine with alternating S-bends",
      { { 0, 10 }, { 25, -5 }, { 50, 12 }, { 75, -5 }, { 100, 10 }, { 108, 28 }, { 80, 42 }, { 50, 30 }, { 20, 42 }, { -8, 28 } },
      PathClosure::closed },
    { "circuit",
      "Closed rounded circuit",
      { { 0, 0 }, { 45, -10 }, { 90, 0 }, { 100, 20 }, { 90, 40 }, { 45, 50 }, { 0, 40 }, { -10, 20 } },
      PathClosure::closed },
    { "slalom", "Closed slalom through alternating gates", slalom(), PathClosure::closed },
    { "figure_eight", "Closed self-crossing figure eight", figure_eight(), PathClosure::closed },
    { "hairpins",
      "Closed loop with a tight hairpin at each end",
      { { 5, 13 }, { 78, 13 }, { 91, 16 }, { 94, 20 }, { 91, 24 }, { 78, 27 }, { 5, 27 }, { -8, 24 }, { -11, 20 }, { -8, 16 } },
      PathClosure::closed },
  };
  return all;
}

auto find_scenario(std::string_view name) -> std::optional<Scenario>
{
  const auto& all = scenarios();
  const auto found = std::ranges::find(all, name, &Scenario::name);
  if (found == all.end()) { return std::nullopt; }
  return *found;
}

auto start_pose(const Scenario& scenario) -> VehicleState
{
  const auto start = Path::through_waypoints(scenario.waypoints, scenario.closure).sample(0.0);
  return VehicleState{ .x = start.x, .y = start.y, .yaw = start.yaw, .speed = 0.0 };
}

}// namespace app
