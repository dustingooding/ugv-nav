#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cstdint>
#include <memory>
#include <numbers>
#include <optional>
#include <vector>

#include "control/local_map.hpp"
#include "control/surface.hpp"
#include "control/terrain.hpp"

using Catch::Approx;
using control::LocalMap;

namespace {
auto default_vehicle() -> control::SpeedProfileParams
{
  return { .ground = control::GroundCapability{ .terrain = {}, .body = {}, .limits = {} } };
}

// A 4 m x 2 m outline about base_link.
auto test_footprint() -> costmap::Footprint
{
  return {
    .outline = { { .x = 2.0, .y = 1.0 }, { .x = -2.0, .y = 1.0 }, { .x = -2.0, .y = -1.0 }, { .x = 2.0, .y = -1.0 } }
  };
}

// A map of dry ground rising `grade` to the east, sensed with certainty in the slope and with `confidence` in the
// surface.
auto map_at(costmap::Point place, double grade = 0.0, double confidence = 0.7) -> LocalMap
{
  control::GroundSensing sensing;
  sensing.sensor.set_source("terrain", control::terrain_source({ .grade_east = grade }, 1.0));
  sensing.sensor.set_source("surface", control::surface_source({}, confidence));
  LocalMap map{ sensing,
    { .ground = control::GroundCapability{ .terrain = {}, .body = {}, .limits = {} } },
    test_footprint(),
    { .size = 20.0 },
    place };
  map.move_to(place, {});
  return map;
}

auto slide_at(double x, double y, std::uint64_t sequence = 1) -> std::vector<costmap::GroundReading>
{
  return { { .sequence = sequence,
    .pose = { .x = x, .y = y, .yaw = 0.0 },
    .position_tolerance = 0.05,
    .property = costmap::GroundProperty::grip,
    .value = 0.05,
    .tolerance = 0.02,
    .least = false } };
}

auto cost_at(const LocalMap& map, double x, double y) -> double { return map.costmap()->at(x, y)->value; }
}// namespace

TEST_CASE("Local map: a slide raises the cost under the outline at once", "[local_map]")
{
  auto map = map_at({});
  const double before = cost_at(map, 1.0, 0.0);

  map.add_readings(slide_at(0.0, 0.0));

  CHECK(cost_at(map, 1.0, 0.0) > before + 20.0);
  CHECK(cost_at(map, 1.0, 5.0) == Approx(before));
}

TEST_CASE("Local map: learned ground shows again when the window comes back", "[local_map]")
{
  auto map = map_at({ .x = 3.2, .y = -1.7 });
  map.add_readings(slide_at(3.0, 0.0));
  const double learned = cost_at(map, 3.0, 0.0);

  map.costmap()->recenter({ .x = 63.0, .y = 0.0 });
  REQUIRE_FALSE(map.costmap()->at(3.0, 0.0).has_value());
  map.costmap()->recenter({ .x = 3.0, .y = 0.0 });

  CHECK(cost_at(map, 3.0, 0.0) == Approx(learned));
}

TEST_CASE("Local map: a slide on a slope makes no cell lethal", "[local_map]")
{
  auto map = map_at({}, 0.2, 0.95);

  map.add_readings(slide_at(0.0, 0.0));

  CHECK(cost_at(map, 0.0, 0.0) > 230.0);
  CHECK(cost_at(map, 0.0, 0.0) <= costmap::max_graded);
}

TEST_CASE("Local map: it forgets the ground that is far behind the vehicle", "[local_map]")
{
  auto map = map_at({});
  map.add_readings(slide_at(0.0, 0.0));
  REQUIRE(map.ground().at(0.0, 0.0).grip.value < 0.5);

  map.add_readings(slide_at(LocalMap::memory + 10.0, 0.0, 100));

  CHECK(map.ground().at(0.0, 0.0).grip.value == Approx(1.0));
  CHECK(map.ground().at(LocalMap::memory + 10.0, 0.0).grip.value < 0.5);
}

namespace {
constexpr double ice = 0.1;

// A map without sensing, or with sensors that see ice out to `range` [m].
auto map_with_ice_in_range(std::optional<double> range) -> LocalMap
{
  std::optional<control::GroundSensing> sensing;
  if (range) {
    sensing = control::GroundSensing{ .sensor = {}, .range = *range };
    sensing->sensor.set_source("surface", control::surface_source({ .grip = ice }, 0.6));
  }
  LocalMap map{ sensing,
    { .ground = control::GroundCapability{ .terrain = {}, .body = {}, .limits = {} } },
    test_footprint(),
    { .size = 20.0 },
    {} };
  map.move_to({}, {});
  return map;
}

// Level ground of grip `grip` around the origin, as the planner's map states it, and `earlier` from earlier drives.
auto snapshot_with(double grip, const costmap::GroundSource& earlier = {}) -> std::shared_ptr<const costmap::GroundSnapshot>
{
  costmap::GroundMap map;
  map.set_source("terrain", control::terrain_source({}, 0.6));
  map.set_source("surface", control::surface_source({ .grip = grip }, 0.6));
  return std::make_shared<const costmap::GroundSnapshot>(
    costmap::snapshot_of(map, earlier, costmap::GridGeometry::around({}, 40.0, 0.5)));
}

auto grip_at(const LocalMap& map, double x, double y) -> costmap::Estimate { return map.ground().at(x, y).grip; }
}// namespace

TEST_CASE("Local map: without a snapshot and without sensing, the ground is unknown and not lethal", "[local_map]")
{
  const auto map = map_with_ice_in_range(std::nullopt);

  CHECK(grip_at(map, 1.0, 0.0).confidence == 0.0);
  CHECK(cost_at(map, 1.0, 0.0) == Approx(control::unknown_ground_cost(default_vehicle(), {})));
}

TEST_CASE("Local map: without sensing, it holds the ground of the planner's snapshot", "[local_map]")
{
  auto map = map_with_ice_in_range(std::nullopt);

  map.take(snapshot_with(1.0));
  const double dry = cost_at(map, 1.0, 0.0);
  map.take(snapshot_with(0.3));

  CHECK(grip_at(map, 1.0, 0.0).value == Approx(0.3));
  CHECK(cost_at(map, 1.0, 0.0) > dry + 10.0);
}

TEST_CASE("Local map: sensed ground replaces the snapshot within the range, also after the vehicle left", "[local_map]")
{
  auto map = map_with_ice_in_range(5.0);
  map.take(snapshot_with(1.0));
  const double dry = cost_at(map, 8.0, 0.0);
  CHECK(grip_at(map, 4.0, 0.0).value == Approx(ice));
  CHECK(grip_at(map, 8.0, 0.0).value == Approx(1.0));

  map.move_to({ .x = 6.0, .y = 0.0 }, {});

  CHECK(grip_at(map, 8.0, 0.0).value == Approx(ice));
  CHECK(cost_at(map, 8.0, 0.0) > dry + 10.0);
  CHECK(grip_at(map, -2.0, 0.0).value == Approx(ice));
}

TEST_CASE("Local map: a new snapshot keeps what the vehicle learned on this drive", "[local_map]")
{
  auto map = map_with_ice_in_range(std::nullopt);
  map.take(snapshot_with(1.0));
  map.add_readings(slide_at(0.0, 0.0));
  const auto learned = grip_at(map, 0.0, 0.0);

  map.take(snapshot_with(1.0));

  CHECK(grip_at(map, 0.0, 0.0) == learned);
  CHECK(learned.value < 0.5);
}

TEST_CASE("Local map: ground that the vehicle learned on an earlier drive raises the cost and is not lethal",
  "[local_map]")
{
  const auto slid_before = [](double, double) {
    return costmap::GroundSample{ .grip = costmap::Estimate{ .value = 0.001, .confidence = 0.99 } };
  };
  auto map = map_with_ice_in_range(std::nullopt);
  map.take(snapshot_with(1.0));
  const double before = cost_at(map, 1.0, 0.0);

  map.take(snapshot_with(1.0, slid_before));

  CHECK(cost_at(map, 1.0, 0.0) > before + 20.0);
  CHECK(cost_at(map, 1.0, 0.0) <= costmap::max_graded);
}

namespace {
// The ground of the planner's map: ice east of x = 5 m, on ground that rises to the east by `grade`.
auto snapshot_with_ice_in_the_east(double grade = 0.0) -> std::shared_ptr<const costmap::GroundSnapshot>
{
  costmap::GroundMap map;
  map.set_source("terrain", control::terrain_source({ .grade_east = grade }, 0.6));
  map.set_source("surface", [](double x, double) {
    return costmap::GroundSample{ .grip = costmap::Estimate{ .value = x > 5.0 ? ice : 1.0, .confidence = 0.6 },
      .drag = costmap::Estimate{ .value = 1.0, .confidence = 0.6 } };
  });
  return std::make_shared<const costmap::GroundSnapshot>(
    costmap::snapshot_of(map, {}, costmap::GridGeometry::around({}, 40.0, 0.5)));
}
}// namespace

TEST_CASE("Local map: when odom moves in map, the ground of the snapshot stays in its place in map", "[local_map][odom]")
{
  auto map = map_with_ice_in_range(std::nullopt);
  map.take(snapshot_with_ice_in_the_east());
  const double dry = cost_at(map, 3.0, 0.0);

  map.move_to({}, { .translation = { 3.0, 0.0 } });

  CHECK(grip_at(map, 3.0, 0.0).value == Approx(ice));
  CHECK(grip_at(map, 1.0, 0.0).value == Approx(1.0));
  CHECK(cost_at(map, 3.0, 0.0) > dry + 10.0);
}

TEST_CASE("Local map: when odom turns in map, the ground of the snapshot turns with map", "[local_map][odom]")
{
  auto map = map_with_ice_in_range(std::nullopt);
  map.take(snapshot_with_ice_in_the_east(0.2));

  // The x axis of odom points north in map, so east in map is -y in odom.
  map.move_to({}, { .rotation = 0.5 * std::numbers::pi });

  CHECK(grip_at(map, 0.0, -7.0).value == Approx(ice));
  CHECK(grip_at(map, 7.0, 0.0).value == Approx(1.0));
  const auto ground = map.ground().at(0.0, 0.0);
  CHECK(ground.grade_east.value == Approx(0.0).margin(1e-9));
  CHECK(ground.grade_north.value == Approx(-0.2));
}

TEST_CASE("Local map: a snapshot goes onto the map where odom lies in map", "[local_map][odom]")
{
  auto map = map_with_ice_in_range(std::nullopt);
  map.move_to({}, { .translation = { 3.0, 0.0 } });

  map.take(snapshot_with_ice_in_the_east());

  CHECK(grip_at(map, 3.0, 0.0).value == Approx(ice));
  CHECK(grip_at(map, 1.0, 0.0).value == Approx(1.0));
}

TEST_CASE("Local map: ground that the vehicle sensed or learned stays in its place in odom", "[local_map][odom]")
{
  auto map = map_with_ice_in_range(2.0);
  map.take(snapshot_with(1.0));
  map.add_readings(slide_at(6.0, 0.0));
  const auto learned = grip_at(map, 6.0, 0.0);

  map.move_to({}, { .translation = { 3.0, 0.0 }, .rotation = 0.1 });

  CHECK(grip_at(map, 1.0, 0.0).value == Approx(ice));
  CHECK(grip_at(map, 6.0, 0.0).value == Approx(learned.value));
}

TEST_CASE("Local map: with a new odom in another place, it forgets the ground that the vehicle sensed and learned",
  "[local_map][odom]")
{
  auto map = map_with_ice_in_range(2.0);
  map.take(snapshot_with(1.0));
  map.add_readings(slide_at(6.0, 0.0));
  map.move_to({ .x = 8.0, .y = 0.0 }, { .translation = { 3.0, 0.0 } });

  map.start_odom();
  map.move_to({ .x = 8.0, .y = 0.0 }, {});

  CHECK(grip_at(map, 0.0, 0.0).value == Approx(1.0));
  CHECK(grip_at(map, 4.5, 0.0).value == Approx(1.0));
  CHECK(cost_at(map, 4.5, 0.0) == Approx(cost_at(map, 4.5, 5.0)));
}

TEST_CASE("Local map: with a new odom in the same place, it keeps the ground that the vehicle learned", "[local_map][odom]")
{
  auto map = map_with_ice_in_range(std::nullopt);
  map.add_readings(slide_at(0.0, 0.0));

  map.start_odom();
  map.move_to({}, {});

  CHECK(grip_at(map, 0.0, 0.0).value < 0.5);
}

TEST_CASE("Local map: in reverse, the outline on the direction of travel covers the ground that the body covers",
  "[local_map][reverse]")
{
  LocalMap map{ std::nullopt,
    default_vehicle(),
    { .outline = { { .x = 4.0, .y = 1.0 }, { .x = -1.0, .y = 1.0 }, { .x = -1.0, .y = -1.0 }, { .x = 4.0, .y = -1.0 } } },
    { .size = 20.0 },
    {} };

  map.set_travel_direction(control::TravelDirection::reverse);
  map.set_travel_direction(control::TravelDirection::reverse);

  CHECK(map.costmap()->footprint().contains({ .x = -3.0, .y = 0.0 }));
  CHECK_FALSE(map.costmap()->footprint().contains({ .x = 3.0, .y = 0.0 }));

  map.set_travel_direction(control::TravelDirection::forward);

  CHECK(map.costmap()->footprint().contains({ .x = 3.0, .y = 0.0 }));
}
