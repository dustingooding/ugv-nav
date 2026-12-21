#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <vector>

#include "app/planner_map.hpp"
#include "shipped_vehicles.hpp"

namespace {
auto on_ground(const std::string& terrain, const std::string& surface) -> app::AppSettings
{
  auto settings = shipped::settings();
  settings.vehicle = "f150";
  settings.terrain = terrain;
  settings.surface = surface;
  return settings;
}

void set_terrain_confidence(app::AppSettings& settings, double confidence)
{
  std::ranges::find(settings.terrains, settings.terrain, &app::TerrainPreset::name)->confidence = confidence;
}

auto straight(double from_x, double from_y, double to_x, double to_y) -> control::Path
{
  return control::Path::through_waypoints(
    std::vector<control::Waypoint>{ { from_x, from_y }, { to_x, to_y } }, control::PathClosure::open);
}

auto south_across_the_cliff() -> control::Path { return straight(45.0, 0.0, 45.0, -40.0); }
}// namespace

TEST_CASE("Planner map: a route on flat dry ground is passable at a low cost", "[planner_map]")
{
  const auto map = app::PlannerMap::build(on_ground("flat", "dry"));
  REQUIRE(map.has_value());
  const auto verdict = map->judge(straight(0.0, 0.0, 50.0, 0.0));
  CHECK_FALSE(verdict.impasse.has_value());
  CHECK(verdict.cost.mean > 0.0);
  CHECK(verdict.cost.highest < 64.0);
  CHECK(verdict.cost.length > 49.0);
}

TEST_CASE("Planner map: a route across a cliff known with certainty is impassable on lethal ground",
  "[planner_map]")
{
  auto settings = on_ground("cliffs", "dry");
  set_terrain_confidence(settings, 1.0);
  for (auto& surface : settings.surfaces) { surface.confidence = 1.0; }
  const auto verdict = app::PlannerMap::build(settings)->judge(south_across_the_cliff());
  REQUIRE(verdict.impasse.has_value());
  CHECK(verdict.impasse->kind == control::ImpasseKind::lethal_ground);
  // The F-150's nose, 4.7 m ahead of base_link, reaches the wall at y = -24.25 m first.
  CHECK(verdict.impasse->distance > 17.0);
  CHECK(verdict.impasse->distance < 23.0);
}

TEST_CASE("Planner map: a cliff known with moderate confidence is very expensive, not lethal", "[planner_map]")
{
  const auto verdict = app::PlannerMap::build(on_ground("cliffs", "dry"))->judge(south_across_the_cliff());
  CHECK_FALSE(verdict.impasse.has_value());
  CHECK(verdict.cost.highest > 150.0);
}

TEST_CASE("Planner map: a planner without a ground map has no traversability map", "[planner_map]")
{
  auto settings = on_ground("flat", "dry");
  settings.terrain_aware_prediction = false;
  CHECK_FALSE(app::PlannerMap::build(settings).has_value());
}

TEST_CASE("The local map senses the ground with the local confidence: at 1, the cliff wall is lethal there",
  "[planner_map]")
{
  auto settings = on_ground("cliffs", "dry");
  settings.costmap.local_confidence = 1.0;

  const auto local = app::local_costmap_of(settings, { .x = 45.0, .y = -20.0 });
  const auto planner = app::PlannerMap::build(settings);

  CHECK(local->path_cost(std::vector<costmap::Pose>{ { 45.0, -25.0, -1.5708 } }).first_lethal.has_value());
  CHECK_FALSE(planner->judge(south_across_the_cliff()).impasse.has_value());
}

TEST_CASE("Lethal ground sensed on the local map makes the planner's map lethal there", "[planner_map]")
{
  auto settings = on_ground("cliffs", "dry");
  settings.costmap.local_confidence = 1.0;
  const auto local = app::local_costmap_of(settings, { .x = 45.0, .y = -20.0 });
  auto planner = app::PlannerMap::build(settings);

  planner->add_sensed(*local);

  const auto verdict = planner->judge(south_across_the_cliff());
  REQUIRE(verdict.impasse.has_value());
  CHECK(verdict.impasse->kind == control::ImpasseKind::lethal_ground);
}
