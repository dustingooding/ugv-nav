#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <memory>
#include <numbers>
#include <string>
#include <vector>

#include "control/ground_costmap.hpp"
#include "planning/planner_map.hpp"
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

// The local map of a vehicle at `place` that has sensed the ground from there.
auto local_map_at(const app::AppSettings& settings, costmap::Point place) -> control::LocalMap
{
  auto map = app::local_map_of(settings, place, std::make_shared<const control::FrameTransform>()).value();
  map.move_to(place, {});
  return map;
}
}// namespace

TEST_CASE("Planner map: a route on flat dry ground is passable at a low cost", "[planner_map]")
{
  const auto map = planning::PlannerMap::build(app::planner_world(on_ground("flat", "dry")));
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
  const auto verdict = planning::PlannerMap::build(app::planner_world(settings))->judge(south_across_the_cliff());
  REQUIRE(verdict.impasse.has_value());
  CHECK(verdict.impasse->kind == control::ImpasseKind::lethal_ground);
  // The F-150's nose, 4.7 m ahead of base_link, reaches the wall at y = -24.25 m first.
  CHECK(verdict.impasse->distance > 17.0);
  CHECK(verdict.impasse->distance < 23.0);
}

TEST_CASE("Planner map: a route across a cliff known with moderate confidence is impassable, but no cell is lethal",
  "[planner_map]")
{
  const auto verdict =
    planning::PlannerMap::build(app::planner_world(on_ground("cliffs", "dry")))->judge(south_across_the_cliff());
  REQUIRE(verdict.impasse.has_value());
  CHECK(verdict.impasse->kind == control::ImpasseKind::lethal_ground);
  CHECK(verdict.impasse->distance > 17.0);
  CHECK(verdict.impasse->distance < 23.0);
  CHECK(verdict.cost.highest > 150.0);
  CHECK(verdict.cost.highest < costmap::lethal);
}

TEST_CASE("Planner map: a planner without a ground map has no traversability map", "[planner_map]")
{
  auto settings = on_ground("flat", "dry");
  settings.terrain_aware_prediction = false;
  CHECK_FALSE(planning::PlannerMap::build(app::planner_world(settings)).has_value());
}

TEST_CASE("The local map senses the ground with the local confidence: at 1, the cliff wall is lethal there",
  "[planner_map]")
{
  auto settings = on_ground("cliffs", "dry");
  settings.costmap.sensing.confidence = 1.0;
  set_terrain_confidence(settings, 0.0);

  const auto local = local_map_at(settings, { .x = 45.0, .y = -20.0 }).costmap();
  const auto planner = planning::PlannerMap::build(app::planner_world(settings));

  CHECK(local->path_cost(std::vector<costmap::Pose>{ { 45.0, -25.0, -1.5708 } }).first_lethal.has_value());
  CHECK_FALSE(planner->judge(south_across_the_cliff()).impasse.has_value());
}

TEST_CASE("Lethal ground sensed on the local map makes the planner's map lethal there", "[planner_map]")
{
  auto settings = on_ground("cliffs", "dry");
  settings.costmap.sensing.confidence = 1.0;
  set_terrain_confidence(settings, 0.0);
  const auto local = local_map_at(settings, { .x = 45.0, .y = -20.0 }).costmap();
  auto planner = planning::PlannerMap::build(app::planner_world(settings));

  planner->add_sensed(planning::lethal_cells(*local, {}));

  const auto verdict = planner->judge(south_across_the_cliff());
  REQUIRE(verdict.impasse.has_value());
  CHECK(verdict.impasse->kind == control::ImpasseKind::lethal_ground);
}

namespace {
// Slides read along y = 0 from x = 10 m to x = 20 m, one pass, at grip multiplier `grip`.
auto slides_along(double grip) -> std::vector<costmap::GroundReading>
{
  std::vector<costmap::GroundReading> readings;
  std::uint64_t sequence = 1;
  for (double x = 10.0; x <= 20.0; x += 0.5) {
    readings.push_back({ .sequence = sequence++,
      .pose = { .x = x, .y = 0.0, .yaw = 0.0 },
      .position_tolerance = 0.05,
      .property = costmap::GroundProperty::grip,
      .value = grip,
      .tolerance = 0.02,
      .least = false });
  }
  return readings;
}
}// namespace

TEST_CASE("Ground readings put what the vehicle learned onto the planner's map", "[planner_map][learned]")
{
  auto planner = planning::PlannerMap::build(app::planner_world(on_ground("flat", "dry")));
  const auto before = planner->judge(straight(0.0, 0.0, 30.0, 0.0)).cost;

  CHECK(planner->add_readings(slides_along(0.1)));

  CHECK(planner->ground().at(15.0, 0.0).grip.value < 0.2);
  CHECK(planner->ground().at(15.0, 10.0).grip.value == Catch::Approx(1.0));
  const auto after = planner->judge(straight(0.0, 0.0, 30.0, 0.0)).cost;
  CHECK(after.highest > before.highest);
  CHECK(planner->search_costmap().at(15.0, 0.0)->value > planner->search_costmap().at(15.0, 10.0)->value);
}

TEST_CASE("Ground readings off the planner's map change nothing", "[planner_map][learned]")
{
  auto planner = planning::PlannerMap::build(app::planner_world(on_ground("flat", "dry")));
  auto readings = slides_along(0.1);
  for (auto& reading : readings) { reading.pose.x += 1000.0; }
  CHECK_FALSE(planner->add_readings(readings));
}

namespace {
auto rectangle(double min_x, double min_y, double max_x, double max_y) -> std::vector<costmap::Point>
{
  return { { min_x, min_y }, { max_x, min_y }, { max_x, max_y }, { min_x, max_y } };
}

auto with_zones(app::AppSettings settings, std::vector<costmap::Zone> zones) -> app::AppSettings
{
  settings.zone_sets = { { .name = "test", .description = {}, .zones = std::move(zones) } };
  settings.zone_set = "test";
  return settings;
}

auto pond() -> costmap::Zone
{
  return { "pond", costmap::ZoneKind::keep_out, rectangle(20.0, -5.0, 30.0, 5.0) };
}
}// namespace

TEST_CASE("Planner map: a route through a keep-out zone is impassable where the outline reaches the margin",
  "[planner_map][zones]")
{
  auto settings = with_zones(on_ground("flat", "dry"), { pond() });
  settings.costmap.planner.zone_margin = 1.0;
  const auto verdict = planning::PlannerMap::build(app::planner_world(settings))->judge(straight(0.0, 0.0, 50.0, 0.0));
  REQUIRE(verdict.impasse.has_value());
  CHECK(verdict.impasse->kind == control::ImpasseKind::keep_out);
  // The F-150's nose is 4.66 m ahead of base_link: 20 - 1 - 4.66 m.
  CHECK(verdict.impasse->distance == Catch::Approx(14.3).margin(0.3));
}

TEST_CASE("Planner map: a route that leaves the keep-in zone is impassable", "[planner_map][zones]")
{
  const auto settings = with_zones(
    on_ground("flat", "dry"), { { "yard", costmap::ZoneKind::keep_in, rectangle(-10.0, -20.0, 40.0, 20.0) } });
  const auto verdict = planning::PlannerMap::build(app::planner_world(settings))->judge(straight(0.0, 0.0, 50.0, 0.0));
  REQUIRE(verdict.impasse.has_value());
  CHECK(verdict.impasse->kind == control::ImpasseKind::keep_in);
}

TEST_CASE("Planner map: a zone counts beyond the area of the costmap", "[planner_map][zones]")
{
  const auto settings = with_zones(
    on_ground("flat", "dry"), { { "far", costmap::ZoneKind::keep_out, rectangle(200.0, -5.0, 210.0, 5.0) } });
  const auto verdict = planning::PlannerMap::build(app::planner_world(settings))->judge(straight(150.0, 0.0, 250.0, 0.0));
  REQUIRE(verdict.impasse.has_value());
  CHECK(verdict.impasse->kind == control::ImpasseKind::keep_out);
}

TEST_CASE("Planner map: a route that starts in a keep-out zone may leave it", "[planner_map][zones]")
{
  const auto map = planning::PlannerMap::build(app::planner_world(with_zones(on_ground("flat", "dry"), { pond() })));
  CHECK_FALSE(map->judge(straight(25.0, 0.0, 60.0, 0.0)).impasse.has_value());
}

TEST_CASE("Planner map: a planner without a ground map still keeps its routes out of the zones",
  "[planner_map][zones]")
{
  auto settings = with_zones(on_ground("flat", "dry"), { pond() });
  settings.terrain_aware_prediction = false;
  const auto map = planning::PlannerMap::build(app::planner_world(settings));
  REQUIRE(map.has_value());
  CHECK(map->judge(straight(0.0, 0.0, 50.0, 0.0)).impasse->kind == control::ImpasseKind::keep_out);
  CHECK_FALSE(map->judge(straight(0.0, 20.0, 50.0, 20.0)).impasse.has_value());
}

TEST_CASE("Planner map: a widened map judges a route past the first area on the ground there", "[planner_map][area]")
{
  const auto world = app::planner_world(on_ground("flat", "dry"));
  const auto map = planning::PlannerMap::build(world);
  const auto route = straight(300.0, 0.0, 400.0, 0.0);
  const double unknown = control::unknown_ground_cost(world.vehicle, world.map.ground, world.learned);
  REQUIRE(map->judge(route).cost.highest == unknown);

  const auto wider = map->widened_for({ { { 300.0, 0.0 }, { 400.0, 0.0 } } });

  REQUIRE(wider.has_value());
  CHECK(wider->judge(route).cost.highest < unknown);
}

TEST_CASE("Planner map: a widened map equals a map built over the wider area", "[planner_map][area]")
{
  const auto settings = with_zones(on_ground("cliffs", "mud"), { pond() });
  const auto wider = planning::PlannerMap::build(app::planner_world(settings))->widened_for({ { { 0.0, 0.0 }, { 250.0, -100.0 } } });
  REQUIRE(wider.has_value());

  const auto built = planning::PlannerMap::build(app::planner_world(settings), wider->area());

  CHECK(wider->costmap().nav2_values() == built->costmap().nav2_values());
  CHECK(wider->search_costmap().nav2_values() == built->search_costmap().nav2_values());
}

TEST_CASE("Planner map: ground that the vehicle sensed past the area is lethal on the wider map", "[planner_map][area]")
{
  auto map = planning::PlannerMap::build(app::planner_world(on_ground("flat", "dry")));
  map->add_sensed({ { .x = 300.25, .y = 0.25 } });

  const auto wider = map->widened_for({ { { 0.0, 0.0 }, { 300.0, 0.0 } } });

  REQUIRE(wider.has_value());
  CHECK(wider->costmap().nav2_value(300.25, 0.25) == costmap::lethal);
}

TEST_CASE("Planner map: what the vehicle learned past the area counts on the wider map", "[planner_map][area]")
{
  auto map = planning::PlannerMap::build(app::planner_world(on_ground("flat", "dry")));
  const costmap::Pose there{ .x = 300.0, .y = 0.0, .yaw = 0.0 };
  map->add_readings({ { .sequence = 1,
    .pose = there,
    .property = costmap::GroundProperty::drag,
    .value = 6.0,
    .tolerance = 0.1 } });

  const auto wider = map->widened_for({ { { 0.0, 0.0 }, { 300.0, 0.0 } } });

  REQUIRE(wider.has_value());
  CHECK(wider->costmap().at(300.0, 0.0)->value > wider->costmap().at(300.0, 20.0)->value);
}

TEST_CASE("Planner map: ground that the vehicle sensed 25 km from the datum is lethal on the wider map", "[planner_map][area]")
{
  auto map = planning::PlannerMap::build(app::planner_world(on_ground("flat", "dry")));
  map->add_sensed({ { .x = 25'000.25, .y = 0.25 } });

  const auto wider = map->widened_for({ { { 24'950.0, 0.0 }, { 25'050.0, 0.0 } } });

  REQUIRE(wider.has_value());
  CHECK(wider->costmap().nav2_value(25'000.25, 0.25) == costmap::lethal);
}

TEST_CASE("Without sensing, the local map on the planner's snapshot equals the one that senses the same ground",
  "[planner_map][local_map]")
{
  auto settings = on_ground("rolling_hills", "ice_patches");
  const costmap::Point place{ .x = 30.0, .y = 10.0 };
  const auto sensing = local_map_at(settings, place);
  settings.costmap.sensing.enabled = false;
  auto on_snapshot = local_map_at(settings, place);

  on_snapshot.take(std::make_shared<const costmap::GroundSnapshot>(
    planning::PlannerMap::build(app::planner_world(settings))->ground_around(place, 200.0)));

  CHECK(on_snapshot.costmap()->nav2_values() == sensing.costmap()->nav2_values());
}

TEST_CASE("The ground for the local map has the learned ground of earlier drives, and no reading of this drive",
  "[planner_map][local_map]")
{
  auto world = app::planner_world(on_ground("flat", "dry"));
  world.earlier_drives = [](double x, double) {
    return x > 0.0 ? costmap::GroundSample{} : costmap::GroundSample{ .grip = costmap::Estimate{ 0.2, 0.8 } };
  };
  auto map = planning::PlannerMap::build(world);
  REQUIRE(map->add_readings(slides_along(0.1)));

  const auto ground = std::make_shared<const costmap::GroundSnapshot>(map->ground_around({ .x = 10.0, .y = 0.0 }, 60.0));

  CHECK(map->ground().at(15.0, 0.0).grip.value < 0.5);
  CHECK(costmap::prior_source(ground)(15.0, 0.0).grip->value == map->ground().without_learned(15.0, 0.0).grip.value);
  CHECK_FALSE(costmap::earlier_drives_source(ground)(15.0, 0.0).grip.has_value());
  CHECK(costmap::earlier_drives_source(ground)(-5.0, 0.0).grip->value == Catch::Approx(0.2));
}

TEST_CASE("The local map of a vehicle with realistic sensors knows no ground before the planner sends it",
  "[planner_map][local_map]")
{
  auto settings = on_ground("flat", "ice_patches");
  const auto confidence = [&] { return local_map_at(settings, {}).costmap()->at(5.0, 5.0)->confidence; };
  CHECK(confidence() > 0.5);

  settings.sensor_set = "rtk";
  CHECK(confidence() == 0.0);
}

TEST_CASE("The lethal cells of the local map are at their places in map", "[planner_map][local_map][odom]")
{
  costmap::Costmap local{ costmap::GridGeometry::around({}, 10.0, 0.5), {} };
  local.set_layer("ground", [](costmap::Point center) {
    const bool wall = center.x == 2.25 and center.y == 0.25;
    return costmap::Estimate{ .value = wall ? costmap::lethal : 0.0, .confidence = 1.0 };
  });
  local.rebuild();

  const auto cells =
    planning::lethal_cells(local, { .translation = { 10.0, 20.0 }, .rotation = 0.5 * std::numbers::pi });

  REQUIRE(cells.size() == 1);
  CHECK(cells.front().x == Catch::Approx(9.75));
  CHECK(cells.front().y == Catch::Approx(22.25));
}

TEST_CASE("The local map of the X-Maxx has finer cells than the planner's map, on a smaller square", "[planner_map][local_map]")
{
  auto settings = on_ground("flat", "dry");
  settings.vehicle = "x_maxx";

  CHECK(local_map_at(settings, {}).costmap()->geometry().resolution == Catch::Approx(0.25));
  CHECK(local_map_at(settings, {}).costmap()->geometry().columns == 160);
  CHECK(planning::PlannerMap::build(app::planner_world(settings))->costmap().geometry().resolution == Catch::Approx(0.5));
}

TEST_CASE("The local map of a vehicle that states no cell size and no size has those of the settings",
  "[planner_map][local_map]")
{
  auto settings = on_ground("flat", "dry");
  settings.costmap.planner.resolution = 0.4;
  settings.costmap.local_size = 20.0;

  CHECK(local_map_at(settings, {}).costmap()->geometry().resolution == Catch::Approx(0.4));
  CHECK(local_map_at(settings, {}).costmap()->geometry().columns == 50);
}
