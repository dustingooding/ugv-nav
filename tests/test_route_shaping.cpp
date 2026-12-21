#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <vector>

#include "app/route_shaping.hpp"
#include "shipped_vehicles.hpp"

using Catch::Approx;

namespace {
// An F-150 on the cliffs, with the terrain and the surface known with certainty: the cliff wall is lethal.
auto certain_cliffs() -> app::AppSettings
{
  auto settings = shipped::settings();
  settings.vehicle = "f150";
  settings.terrain = "cliffs";
  for (auto& preset : settings.terrains) { preset.confidence = 1.0; }
  for (auto& preset : settings.surfaces) { preset.confidence = 1.0; }
  return settings;
}

auto profile_of(const app::AppSettings& settings) -> control::SpeedProfileParams
{
  return app::with_active_setup(
    settings, [&](const auto& setup) { return app::simulation_config(settings, setup).speed_profile; });
}

auto shaped(const std::vector<control::Waypoint>& waypoints, const control::LearnedGround& learned = {})
  -> app::ShapedRoute
{
  static const auto settings = certain_cliffs();
  static const auto map = app::PlannerMap::build(settings);
  return app::shape_route(
    waypoints, control::PathClosure::open, profile_of(settings), learned, *map, settings.costmap.search);
}

// A lane beside the foot of the cliff: the outline covers the wall near the turn onto the lane.
const std::vector<control::Waypoint> lane_beside_the_cliff{ { 0, 0 }, { 30, -12 }, { 36, -22 }, { 65, -22 } };

auto is_drawn(const control::Waypoint& waypoint) -> bool { return waypoint.kind != control::WaypointKind::searched; }
}// namespace

TEST_CASE("Route shaping leaves a traversable route as the operator drew it", "[route_shaping]")
{
  const std::vector<control::Waypoint> drawn{ { 0, 0 }, { 45, 0 } };

  const auto route = shaped(drawn);

  CHECK(route.legs.empty());
  CHECK(route.waypoints.size() == drawn.size());
  CHECK_FALSE(route.impasse.has_value());
}

TEST_CASE("Route shaping searches a leg that crosses lethal ground, and the shaped route is traversable",
  "[route_shaping]")
{
  const auto route = shaped(lane_beside_the_cliff);

  REQUIRE_FALSE(route.legs.empty());
  CHECK(route.legs.front().leg == 1);
  CHECK(route.legs.front().added_length > 0.0);
  CHECK_FALSE(route.impasse.has_value());
  CHECK(std::ranges::any_of(
    route.waypoints, [](const auto& waypoint) { return waypoint.kind == control::WaypointKind::searched; }));
}

TEST_CASE("Route shaping keeps every drawn waypoint in order", "[route_shaping]")
{
  const auto route = shaped(lane_beside_the_cliff);

  std::vector<control::Waypoint> kept;
  std::ranges::copy_if(route.waypoints, std::back_inserter(kept), is_drawn);
  REQUIRE(kept.size() == lane_beside_the_cliff.size());
  for (std::size_t i = 0; i < kept.size(); ++i) {
    CHECK(kept[i].x == Approx(lane_beside_the_cliff[i].x).margin(1e-6));
    CHECK(kept[i].y == Approx(lane_beside_the_cliff[i].y).margin(1e-6));
  }
}

TEST_CASE("Route shaping cannot search around a waypoint on lethal ground: the route stays impassable",
  "[route_shaping]")
{
  const std::vector<control::Waypoint> drawn{ { 0, 0 }, { 45, -25.5 } };

  const auto route = shaped(drawn);

  CHECK(route.legs.empty());
  REQUIRE(route.impasse.has_value());
  CHECK(route.impasse->kind == control::ImpasseKind::lethal_ground);
}

TEST_CASE("Route shaping that finds no traversable way keeps the route as drawn, with its own impasse",
  "[route_shaping]")
{
  // Up the cliff. On ground of little learned grip, the way around by a ramp has a side slope that the vehicle cannot
  // hold.
  const std::vector<control::Waypoint> drawn{ { 45, 0 }, { 45, -40 } };

  const auto route = shaped(drawn, { .grip = 2.0 });

  CHECK(route.legs.empty());
  CHECK(route.waypoints.size() == drawn.size());
  REQUIRE(route.impasse.has_value());
  CHECK(route.impasse->kind == control::ImpasseKind::lethal_ground);
}

TEST_CASE("Route shaping takes a way with no margin when no way has the margin", "[route_shaping]")
{
  const auto settings = certain_cliffs();
  const auto map = app::PlannerMap::build(settings);
  // Up the cliff by a ramp. With this margin, the F-150 does not hold any climb.
  auto search = settings.costmap.search;
  search.margin = 0.95;

  const auto route = app::shape_route(
    { { 45, 0 }, { 45, -40 } }, control::PathClosure::open, profile_of(settings), {}, *map, search);

  CHECK_FALSE(route.legs.empty());
  CHECK_FALSE(route.impasse.has_value());
}
