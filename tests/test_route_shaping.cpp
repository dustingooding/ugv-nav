#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <vector>

#include "planning/route_shaping.hpp"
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
  -> planning::ShapedRoute
{
  static const auto settings = certain_cliffs();
  static const auto map = planning::PlannerMap::build(app::planner_world(settings));
  return planning::shape_route(
    waypoints, control::PathClosure::open, profile_of(settings), learned, *map, settings.costmap.planner.search);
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
  const auto map = planning::PlannerMap::build(app::planner_world(settings));
  // Up the cliff by a ramp. With this margin, the F-150 does not hold any climb.
  auto search = settings.costmap.planner.search;
  search.margin = 0.95;

  const auto route = planning::shape_route(
    { { 45, 0 }, { 45, -40 } }, control::PathClosure::open, profile_of(settings), {}, *map, search);

  CHECK_FALSE(route.legs.empty());
  CHECK_FALSE(route.impasse.has_value());
}

namespace {
auto rectangle(double min_x, double min_y, double max_x, double max_y) -> std::vector<costmap::Point>
{
  return { { min_x, min_y }, { max_x, min_y }, { max_x, max_y }, { min_x, max_y } };
}

auto flat_with_zones(const std::string& vehicle, std::vector<costmap::Zone> zones) -> app::AppSettings
{
  auto settings = shipped::settings();
  settings.vehicle = vehicle;
  settings.zone_sets = { { .name = "test", .description = {}, .zones = std::move(zones) } };
  settings.zone_set = "test";
  return settings;
}

auto shaped_on(const app::AppSettings& settings,
  const std::vector<control::Waypoint>& waypoints,
  std::optional<double> start_yaw = std::nullopt) -> planning::ShapedRoute
{
  const auto map = planning::PlannerMap::build(app::planner_world(settings));
  return planning::shape_route(
    waypoints, control::PathClosure::open, profile_of(settings), {}, *map, settings.costmap.planner.search, 0, start_yaw);
}
}// namespace

TEST_CASE("Route shaping takes every vehicle around a keep-out zone across a leg", "[route_shaping][zones]")
{
  for (const std::string vehicle : { "f150", "x_maxx", "warthog" }) {
    INFO(vehicle);
    const auto settings =
      flat_with_zones(vehicle, { { "pond", costmap::ZoneKind::keep_out, rectangle(25.0, -5.0, 35.0, 5.0) } });

    const auto route = shaped_on(settings, { { 0, 0 }, { 60, 0 } });

    CHECK(route.legs.size() == 1);
    CHECK_FALSE(route.impasse.has_value());
  }
}

TEST_CASE("Route shaping stays inside the keep-in zone on its way around a keep-out zone", "[route_shaping][zones]")
{
  // The way north of the pond is shorter, but it is outside the yard.
  const auto settings = flat_with_zones("f150",
    { { "yard", costmap::ZoneKind::keep_in, rectangle(-20.0, -40.0, 80.0, 6.0) },
      { "pond", costmap::ZoneKind::keep_out, rectangle(25.0, -8.0, 35.0, 5.0) } });

  const auto route = shaped_on(settings, { { 0, 0 }, { 60, 0 } });

  CHECK_FALSE(route.impasse.has_value());
  CHECK(std::ranges::any_of(route.waypoints, [](const auto& waypoint) { return waypoint.y < -8.0; }));
}

TEST_CASE("Route shaping finds a way from a vehicle that stopped short of a zone", "[route_shaping][zones]")
{
  // The nose is 1 m from the zone, as after a stop short of it.
  const auto settings =
    flat_with_zones("warthog", { { "pond", costmap::ZoneKind::keep_out, rectangle(25.0, -5.0, 35.0, 5.0) } });

  const auto route = shaped_on(settings, { { 23.3, 0 }, { 60, 0 } }, 0.0);

  CHECK(route.legs.size() == 1);
  CHECK_FALSE(route.impasse.has_value());
}

TEST_CASE("Route shaping cannot reach a waypoint in a keep-out zone", "[route_shaping][zones]")
{
  const auto settings =
    flat_with_zones("f150", { { "pond", costmap::ZoneKind::keep_out, rectangle(25.0, -5.0, 35.0, 5.0) } });

  const auto route = shaped_on(settings, { { 0, 0 }, { 30, 0 }, { 60, 0 } });

  REQUIRE(route.impasse.has_value());
  CHECK(route.impasse->kind == control::ImpasseKind::keep_out);
}
