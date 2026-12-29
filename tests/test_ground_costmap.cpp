#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <memory>
#include <numbers>

#include "control/ground_costmap.hpp"

using Catch::Approx;
using control::GroundCapability;
using control::GroundCostParams;
using control::SpeedProfileParams;
using costmap::Estimate;
using costmap::GroundEstimate;

namespace {
// A vehicle with the default body (μ 0.9) and limits, on the ground of the map.
auto default_vehicle() -> SpeedProfileParams
{
  return { .ground = GroundCapability{ .terrain = {}, .body = {}, .limits = {} } };
}

// A vehicle whose drive delivers at most 1 m/s²: it cannot climb a 20% grade.
auto weak_drive_vehicle() -> SpeedProfileParams
{
  auto vehicle = default_vehicle();
  vehicle.ground->limits.max_acceleration = 1.0;
  return vehicle;
}

// Ground known with certainty: a plane rising `grade` to the east, with the given grip and drag multipliers.
auto certain_ground(double grade, double grip = 1.0, double drag = 1.0) -> GroundEstimate
{
  return { .grade_east = { .value = grade, .confidence = 1.0 },
    .grade_north = { .value = 0.0, .confidence = 1.0 },
    .grip = { .value = grip, .confidence = 1.0 },
    .drag = { .value = drag, .confidence = 1.0 } };
}

auto assess(const GroundEstimate& ground, const SpeedProfileParams& vehicle = default_vehicle())
{
  return control::assess_ground(vehicle, ground, GroundCostParams{});
}
}// namespace

TEST_CASE("Ground costmap: the terrain source gives the gradient with its confidence", "[ground_costmap]")
{
  const control::Terrain terrain{ .grade_east = 0.1, .grade_north = -0.05 };
  const auto sample = control::terrain_source(terrain, 0.6)(3.0, 4.0);
  REQUIRE(sample.grade_east.has_value());
  CHECK(sample.grade_east->value == Approx(0.1));
  CHECK(sample.grade_north->value == Approx(-0.05));
  CHECK(sample.grade_east->confidence == Approx(0.6));
  CHECK_FALSE(sample.grip.has_value());
}

TEST_CASE("Ground costmap: the surface source gives grip and drag with its confidence", "[ground_costmap]")
{
  const control::SurfaceField mud{ .grip = 0.5, .drag = 6.0 };
  const auto sample = control::surface_source(mud, 0.6)(0.0, 0.0);
  REQUIRE(sample.grip.has_value());
  CHECK(sample.grip->value == Approx(0.5));
  CHECK(sample.drag->value == Approx(6.0));
  CHECK(sample.drag->confidence == Approx(0.6));
  CHECK_FALSE(sample.grade_east.has_value());
}

TEST_CASE("Ground costmap: flat dry ground is cheap and passable", "[ground_costmap]")
{
  const auto assessment = assess(certain_ground(0.0));
  CHECK_FALSE(assessment.lethal);
  CHECK(assessment.graded < 0.1);
}

TEST_CASE("Ground costmap: a slope that no heading can hold is lethal", "[ground_costmap]")
{
  CHECK(assess(certain_ground(1.5)).lethal);
}

TEST_CASE("Ground costmap: a modest slope on ice that no heading can hold is lethal", "[ground_costmap]")
{
  CHECK(assess(certain_ground(0.3, 0.1)).lethal);
}

TEST_CASE("Ground costmap: a grade too steep to climb is passable when another heading holds it", "[ground_costmap]")
{
  CHECK_FALSE(assess(certain_ground(0.2), weak_drive_vehicle()).lethal);
}

TEST_CASE("Ground costmap: mud that the drive cannot push through on the level is lethal", "[ground_costmap]")
{
  auto vehicle = default_vehicle();
  vehicle.ground->limits.max_acceleration = 0.5;
  CHECK(assess(certain_ground(0.0, 1.0, 5.0), vehicle).lethal);
}

TEST_CASE("Ground costmap: a slope costs more than flat ground", "[ground_costmap]")
{
  CHECK(assess(certain_ground(0.2)).graded > assess(certain_ground(0.0)).graded);
}

TEST_CASE("Ground costmap: slick ground costs more than dry ground", "[ground_costmap]")
{
  CHECK(assess(certain_ground(0.0, 0.3)).graded > assess(certain_ground(0.0)).graded);
}

TEST_CASE("Ground costmap: sticky ground costs more than dry ground", "[ground_costmap]")
{
  CHECK(assess(certain_ground(0.0, 1.0, 4.0)).graded > assess(certain_ground(0.0)).graded);
}

TEST_CASE("Ground costmap: a slope past 45 degrees is as expensive as a passable cell gets", "[ground_costmap]")
{
  auto vehicle = default_vehicle();
  vehicle.ground->body.traction_coefficient = 3.0;
  vehicle.ground->limits.max_acceleration = 30.0;
  const auto assessment = assess(certain_ground(1.1), vehicle);
  CHECK_FALSE(assessment.lethal);
  CHECK(assessment.graded == Approx(1.0));
}

TEST_CASE("Ground costmap: the layer gives a lethal cell the lethal cost with its confidence", "[ground_costmap]")
{
  auto map = std::make_shared<costmap::GroundMap>();
  map->set_source("terrain", control::terrain_source(control::Terrain{ .grade_east = 1.5 }, 1.0));
  map->set_source("surface", control::surface_source(control::SurfaceField{}, 1.0));
  const auto cost = control::ground_cost_layer(map, default_vehicle(), GroundCostParams{})({ .x = 0.0, .y = 0.0 });
  CHECK(cost.value == Approx(costmap::lethal));
  CHECK(cost.confidence == Approx(1.0));
}

namespace {
// The cost of ground with a grade to the east, whose terrain and surface are known with a confidence each.
auto cost_of(const control::Terrain& terrain,
  double terrain_confidence,
  const control::SurfaceField& surface,
  double surface_confidence,
  const GroundCostParams& params = {}) -> Estimate
{
  auto map = std::make_shared<costmap::GroundMap>();
  map->set_source("terrain", control::terrain_source(terrain, terrain_confidence));
  map->set_source("surface", control::surface_source(surface, surface_confidence));
  return control::ground_cost_layer(map, default_vehicle(), params)({ .x = 0.0, .y = 0.0 });
}

auto with_risk(double risk) -> GroundCostParams { return { .risk = risk }; }
const control::SurfaceField dry{};
const control::SurfaceField stream{ .grip = 0.35, .drag = 4.0 };
}// namespace

TEST_CASE("Ground costmap: a passable cell is as well known as its best known property", "[ground_costmap]")
{
  CHECK(cost_of({}, 0.6, dry, 0.9).confidence == Approx(0.9));
  CHECK(cost_of({}, 0.0, dry, 0.9).confidence == Approx(0.9));
}

TEST_CASE("Ground costmap: a lethal cell is as well known as its least known property", "[ground_costmap]")
{
  const auto cost = cost_of({ .grade_east = 1.5 }, 1.0, dry, 0.6);

  CHECK(cost.value == Approx(costmap::lethal));
  CHECK(cost.confidence == Approx(0.6));
}

TEST_CASE("Ground costmap: a moderate confidence hardly changes the cost of the ground", "[ground_costmap]")
{
  for (const auto& surface : { dry, stream }) {
    const double certain = cost_of({}, 1.0, surface, 1.0).value;
    CHECK(cost_of({}, 0.6, surface, 0.6).value == Approx(certain).margin(5.0));
  }
}

TEST_CASE("Ground costmap: a poorly known slope does not hide a well known surface", "[ground_costmap]")
{
  const double dry_cost = cost_of({}, 0.1, dry, 0.99).value;
  const double stream_cost = cost_of({}, 0.1, stream, 0.99).value;

  CHECK(stream_cost - dry_cost
        == Approx(cost_of({}, 1.0, stream, 1.0).value - cost_of({}, 1.0, dry, 1.0).value).margin(2.0));
}

TEST_CASE("Ground costmap: ground that nobody knows costs as level wet ground", "[ground_costmap]")
{
  const double unknown = control::unknown_ground_cost(default_vehicle(), GroundCostParams{});

  CHECK(unknown == Approx(cost_of({}, 1.0, { .grip = 0.55, .drag = 1.0 }, 1.0).value));
  CHECK(cost_of({}, 1e-6, stream, 1e-6).value == Approx(unknown).margin(0.1));
}

TEST_CASE("Ground costmap: ground that is known to be bad costs more than ground that nobody knows", "[ground_costmap]")
{
  CHECK(cost_of({}, 0.6, stream, 0.6).value > control::unknown_ground_cost(default_vehicle(), GroundCostParams{}));
}

TEST_CASE("Ground costmap: with risk, uncertain ground costs more, and certain ground costs the same", "[ground_costmap]")
{
  CHECK(cost_of({}, 0.6, dry, 0.6, with_risk(1.0)).value > cost_of({}, 0.6, dry, 0.6).value + 5.0);
  CHECK(cost_of({}, 0.6, dry, 0.6, with_risk(2.0)).value > cost_of({}, 0.6, dry, 0.6, with_risk(1.0)).value);
  CHECK(cost_of({}, 1.0, dry, 1.0, with_risk(1.0)).value == Approx(cost_of({}, 1.0, dry, 1.0).value));
}

TEST_CASE("Ground costmap: risk counts the doubt of each property", "[ground_costmap]")
{
  const double known = cost_of({ .grade_east = 0.1 }, 1.0, dry, 1.0, with_risk(1.0)).value;

  CHECK(cost_of({ .grade_east = 0.1 }, 0.6, dry, 1.0, with_risk(1.0)).value > known);
  CHECK(cost_of({ .grade_east = 0.1 }, 1.0, dry, 0.6, with_risk(1.0)).value > known);
}

TEST_CASE("Ground costmap: risk makes no passable ground lethal", "[ground_costmap]")
{
  const auto cost = cost_of({ .grade_east = 0.2 }, 0.2, { .grip = 0.4 }, 0.2, with_risk(3.0));

  CHECK(cost.value <= costmap::max_graded);
}

TEST_CASE("Ground costmap: the layer reads the map as it is when sampled", "[ground_costmap]")
{
  auto map = std::make_shared<costmap::GroundMap>();
  map->set_source("terrain", control::terrain_source(control::Terrain{}, 1.0));
  map->set_source("surface", control::surface_source(control::SurfaceField{}, 1.0));
  const auto layer = control::ground_cost_layer(map, default_vehicle(), GroundCostParams{});
  map->set_source("terrain", control::terrain_source(control::Terrain{ .grade_east = 1.5 }, 1.0));
  CHECK(layer({ .x = 0.0, .y = 0.0 }).value == Approx(costmap::lethal));
}

namespace {
// The cost of a cell of `ground`, and how much a heading adds to it.
struct HeadingCosts
{
  explicit HeadingCosts(const GroundEstimate& ground)
  {
    auto map = std::make_shared<costmap::GroundMap>();
    map->set_source("prior", [ground](double, double) {
      return costmap::GroundSample{
        .grade_east = ground.grade_east, .grade_north = ground.grade_north, .grip = ground.grip, .drag = ground.drag
      };
    });
    cell = control::ground_cost_layer(map, default_vehicle(), GroundCostParams{})({ .x = 0.0, .y = 0.0 }).value;
    surcharge = control::heading_surcharge(map, default_vehicle(), GroundCostParams{});
  }
  [[nodiscard]] auto along(double yaw) const -> double { return cell + surcharge({ .x = 0.0, .y = 0.0, .yaw = yaw }); }

  double cell{};
  control::HeadingSurcharge surcharge;
};
}// namespace

TEST_CASE("Ground costmap: on level ground no heading adds to the cost", "[ground_costmap]")
{
  const HeadingCosts mud{ certain_ground(0.0, 0.5, 6.0) };
  CHECK(mud.along(0.0) == Approx(mud.cell));
  CHECK(mud.along(2.0) == Approx(mud.cell));
}

TEST_CASE("Ground costmap: the way up a slope costs more than the way down", "[ground_costmap]")
{
  const HeadingCosts slope{ certain_ground(0.15) };
  CHECK(slope.along(0.0) > slope.along(std::numbers::pi) + 5.0);
  CHECK(slope.along(std::numbers::pi) >= slope.cell);
}

TEST_CASE("Ground costmap: up a slope, mud costs more than on the level", "[ground_costmap]")
{
  const HeadingCosts level{ certain_ground(0.0, 0.5, 6.0) };
  const HeadingCosts slope{ certain_ground(0.15, 0.5, 6.0) };
  CHECK(slope.along(0.0) > level.along(0.0) + 5.0);
}

TEST_CASE("Ground costmap: no heading makes passable ground cost more than the highest graded cost", "[ground_costmap]")
{
  const HeadingCosts steep{ certain_ground(0.3, 0.6, 4.0) };
  CHECK(steep.along(0.0) <= costmap::max_graded);
}

TEST_CASE("Ground costmap: the footprint is the chassis outline", "[ground_costmap]")
{
  const control::Chassis chassis;
  const auto footprint = control::footprint_of(chassis);
  REQUIRE(footprint.outline.size() == chassis.outline.size());
  CHECK(footprint.outline[1].x == Approx(chassis.outline[1].x()));
  CHECK(footprint.outline[1].y == Approx(chassis.outline[1].y()));
}

TEST_CASE("Ground costmap: a slope past every tipping limit is lethal although the grip holds it", "[ground_costmap]")
{
  auto vehicle = default_vehicle();
  vehicle.ground->body.traction_coefficient = 4.0;
  vehicle.ground->limits.max_acceleration = 30.0;
  vehicle.ground->limits.max_deceleration = 30.0;
  const auto seventy_degrees = certain_ground(std::tan(70.0 * std::numbers::pi / 180.0));
  REQUIRE_FALSE(assess(seventy_degrees, vehicle).lethal);

  vehicle.ground->tipping = control::tipping_geometry(control::Chassis{}, control::support_polygon(control::Axles{}));
  CHECK(assess(seventy_degrees, vehicle).lethal);
}

TEST_CASE("Ground costmap: the heading check lets a vehicle cross a grade that it cannot climb", "[ground_costmap]")
{
  auto vehicle = weak_drive_vehicle();
  vehicle.ground->terrain.grade_east = 0.2;
  const auto holds = control::heading_check(vehicle, 0.0);

  CHECK_FALSE(holds({ .x = 0.0, .y = 0.0, .yaw = 0.0 }));
  CHECK(holds({ .x = 0.0, .y = 0.0, .yaw = std::numbers::pi / 2.0 }));
}

TEST_CASE("Ground costmap: the margin of the heading check rejects a climb near the drive limit", "[ground_costmap]")
{
  auto vehicle = weak_drive_vehicle();
  vehicle.ground->terrain.grade_east = 0.08;
  const costmap::Pose climbing{ .x = 0.0, .y = 0.0, .yaw = 0.0 };

  CHECK(control::heading_check(vehicle, 0.0)(climbing));
  CHECK_FALSE(control::heading_check(vehicle, 0.3)(climbing));
}

namespace {
// A slope rising 20% to the east, whose grip the map states as `stated` with confidence 0.7 and the vehicle learned as
// 0.05 with confidence 0.95.
auto slope_with_learned_ice(double stated) -> std::shared_ptr<costmap::GroundMap>
{
  auto map = std::make_shared<costmap::GroundMap>();
  map->set_source("terrain", control::terrain_source(control::Terrain{ .grade_east = 0.2 }, 1.0));
  map->set_source("surface", control::surface_source(control::SurfaceField{ .grip = stated }, 0.7));
  map->set_source(
    "learned",
    [](double, double) {
      return costmap::GroundSample{ .grip = Estimate{ .value = 0.05, .confidence = 0.95 },
        .drag = Estimate{ .value = 1.0, .confidence = 0.95 } };
    },
    costmap::GroundSourceKind::learned);
  return map;
}
}// namespace

TEST_CASE("Ground costmap: ice that the vehicle learned on a slope has the highest cost, and is not lethal",
  "[ground_costmap][learned]")
{
  const auto layer = control::ground_cost_layer(slope_with_learned_ice(1.0), default_vehicle(), GroundCostParams{});

  const auto cost = layer({ .x = 0.0, .y = 0.0 });

  CHECK(cost.value == Approx(costmap::max_graded));
  CHECK(cost.confidence > 0.9);
}

TEST_CASE("Ground costmap: a reading that agrees with the map does not make a lethal cell more certain",
  "[ground_costmap][learned]")
{
  const auto layer = control::ground_cost_layer(slope_with_learned_ice(0.05), default_vehicle(), GroundCostParams{});

  const auto cost = layer({ .x = 0.0, .y = 0.0 });

  CHECK(cost.value == Approx(costmap::lethal));
  CHECK(cost.confidence == Approx(0.7));
}

TEST_CASE("Ground costmap: a heading holds on ice that only the vehicle learned", "[ground_costmap][learned]")
{
  auto vehicle = default_vehicle();
  vehicle.ground->terrain.grade_east = 0.2;
  vehicle.ground->ground_map = slope_with_learned_ice(1.0);

  CHECK(control::heading_check(vehicle, 0.0)({ .x = 0.0, .y = 0.0, .yaw = 0.0 }));
}
