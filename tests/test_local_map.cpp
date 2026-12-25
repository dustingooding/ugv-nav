#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cstdint>
#include <string>
#include <vector>

#include "control/local_map.hpp"
#include "control/surface.hpp"
#include "control/terrain.hpp"

using Catch::Approx;
using control::LocalMap;

namespace {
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
  return { { { "terrain", control::terrain_source({ .grade_east = grade }, 1.0) },
             { "surface", control::surface_source({}, confidence) } },
    { .ground = control::GroundCapability{ .terrain = {}, .body = {}, .limits = {} } },
    test_footprint(),
    { .size = 20.0 },
    place };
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
