#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <memory>
#include <vector>

#include "app/app_settings.hpp"
#include "app/terrains.hpp"
#include "control/ground_costmap.hpp"
#include "control/path.hpp"
#include "control/speed_profile.hpp"
#include "control/terrain.hpp"
#include "shipped_vehicles.hpp"

using Catch::Approx;
using control::Escarpment;
using control::Terrain;

namespace {
// A 4 m cliff edge along y = 0 from x = 0 to x = 20, raised on its left (north), with a 2 m wall and 10 m ramps.
auto north_cliff() -> Terrain
{
  Terrain terrain;
  terrain.escarpments = { Escarpment{
    .from_x = 0.0, .from_y = 0.0, .to_x = 20.0, .to_y = 0.0, .height = 4.0, .wall = 2.0, .ramp = 10.0 } };
  return terrain;
}
}// namespace

TEST_CASE("Escarpment: the raised side has its full height", "[terrain][escarpment]")
{
  CHECK(north_cliff().height(10.0, 5.0) == Approx(4.0));
  CHECK(north_cliff().height(10.0, 500.0) == Approx(4.0));
}

TEST_CASE("Escarpment: the low side stays at the base", "[terrain][escarpment]")
{
  CHECK(north_cliff().height(10.0, -5.0) == Approx(0.0));
}

TEST_CASE("Escarpment: the middle of the wall is at half height and steepest", "[terrain][escarpment]")
{
  const auto terrain = north_cliff();
  CHECK(terrain.height(10.0, 0.0) == Approx(2.0));
  const auto gradient = terrain.gradient(10.0, 0.0);
  CHECK(gradient.north == Approx(1.5 * 4.0 / 2.0));
  CHECK(gradient.east == Approx(0.0).margin(1e-12));
}

TEST_CASE("Escarpment: the wall is level outside its width", "[terrain][escarpment]")
{
  const auto terrain = north_cliff();
  CHECK(terrain.gradient(10.0, 1.01).north == Approx(0.0).margin(1e-12));
  CHECK(terrain.gradient(10.0, -1.01).north == Approx(0.0).margin(1e-12));
}

TEST_CASE("Escarpment: the ramps take the raised side down to the base past the ends", "[terrain][escarpment]")
{
  const auto terrain = north_cliff();
  CHECK(terrain.height(-5.0, 5.0) == Approx(2.0));
  CHECK(terrain.height(-10.0, 5.0) == Approx(0.0));
  CHECK(terrain.height(30.0, 5.0) == Approx(0.0));
  CHECK(terrain.gradient(-5.0, 5.0).east == Approx(1.5 * 4.0 / 10.0));
  CHECK(terrain.gradient(25.0, 5.0).east == Approx(-1.5 * 4.0 / 10.0));
}

TEST_CASE("Escarpment: the analytic gradient matches finite differences of the height", "[terrain][escarpment]")
{
  Terrain terrain;
  terrain.escarpments = { Escarpment{
    .from_x = 3.0, .from_y = -2.0, .to_x = -9.0, .to_y = 14.0, .height = -2.5, .wall = 1.5, .ramp = 6.0 } };
  constexpr double step = 1e-5;
  for (const auto [x, y] : { std::pair{ -3.0, 6.0 }, { 0.5, 3.2 }, { 4.0, -4.5 }, { -10.0, 16.0 }, { -2.0, 5.0 } }) {
    const auto gradient = terrain.gradient(x, y);
    CHECK(gradient.east == Approx((terrain.height(x + step, y) - terrain.height(x - step, y)) / (2 * step)).margin(1e-6));
    CHECK(gradient.north == Approx((terrain.height(x, y + step) - terrain.height(x, y - step)) / (2 * step)).margin(1e-6));
  }
}

TEST_CASE("Escarpment: the terrain scale scales the cliff height", "[terrain][escarpment]")
{
  const auto half = app::scaled(north_cliff(), 0.5);
  CHECK(half.height(10.0, 5.0) == Approx(2.0));
}

namespace {
auto on_ground(Terrain terrain) -> control::SpeedProfileParams
{
  control::SpeedProfileParams params{ .ground = control::GroundCapability{
                                        .terrain = std::move(terrain), .body = {}, .limits = {} } };
  params.ground->tipping = control::tipping_geometry(control::Chassis{}, control::support_polygon(control::Axles{}));
  return params;
}

auto straight(double from_x, double from_y, double to_x, double to_y) -> control::Path
{
  return control::Path::through_waypoints(
    std::vector<control::Waypoint>{ { from_x, from_y }, { to_x, to_y } }, control::PathClosure::open);
}
}// namespace

TEST_CASE("Escarpment: a route up the wall is impassable at the wall", "[terrain][escarpment]")
{
  const auto impasse = control::find_impasse(straight(10.0, -20.0, 10.0, 20.0), on_ground(north_cliff()));
  REQUIRE(impasse.has_value());
  CHECK(impasse->kind == control::ImpasseKind::climb);
  CHECK(impasse->distance == Approx(20.0).margin(1.5));
}

TEST_CASE("Escarpment: a route down the wall is impassable at the wall", "[terrain][escarpment]")
{
  const auto impasse = control::find_impasse(straight(10.0, 20.0, 10.0, -20.0), on_ground(north_cliff()));
  REQUIRE(impasse.has_value());
  CHECK(impasse->kind == control::ImpasseKind::descent);
}

TEST_CASE("Escarpment: a route along the foot of the wall is traversable", "[terrain][escarpment]")
{
  CHECK_FALSE(control::find_impasse(straight(0.0, -5.0, 20.0, -5.0), on_ground(north_cliff())).has_value());
}

TEST_CASE("Escarpment: the ground costmap makes the wall lethal and leaves the plateau passable", "[terrain][escarpment]")
{
  auto map = std::make_shared<costmap::GroundMap>();
  map->set_source("terrain", control::terrain_source(north_cliff(), 1.0));
  map->set_source("surface", control::surface_source(control::SurfaceField{}, 1.0));
  costmap::Costmap costmap{ costmap::GridGeometry::covering({ .x = -20.0, .y = -10.0 }, { .x = 40.0, .y = 10.0 }, 0.5),
    costmap::CostmapParams{} };
  costmap.set_layer("ground", control::ground_cost_layer(map, on_ground({}), control::GroundCostParams{}));
  costmap.rebuild();
  CHECK(costmap.nav2_value(10.1, 0.1) == costmap::lethal);
  CHECK(costmap.nav2_value(10.1, 5.1) < costmap::inscribed);
  CHECK(costmap.nav2_value(10.1, -5.1) < costmap::inscribed);
}

TEST_CASE("Escarpment: on the cliffs preset a route up the cliff is impassable at the cliff for the F-150",
  "[terrain][escarpment]")
{
  auto settings = shipped::settings();
  settings.terrain = "cliffs";
  const auto config = app::simulation_config(settings, shipped::f150());
  const auto impasse = control::find_impasse(straight(45.0, 0.0, 45.0, -40.0), config.speed_profile);
  REQUIRE(impasse.has_value());
  CHECK(impasse->kind == control::ImpasseKind::climb);
  CHECK(impasse->distance == Approx(25.0).margin(1.0));
}
