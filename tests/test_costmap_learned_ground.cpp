#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cstdint>
#include <memory>
#include <numbers>

#include "costmap/ground_map.hpp"
#include "costmap/learned_ground.hpp"

using Catch::Approx;
using costmap::Estimate;
using costmap::GroundMap;
using costmap::GroundProperty;
using costmap::GroundReading;
using costmap::GroundSample;
using costmap::LearnedGround;
using costmap::LearnedGroundParams;

namespace {
// 20 m x 20 m of 0.5 m cells from (-10, -10).
auto test_grid() -> costmap::GridGeometry
{
  return costmap::GridGeometry::covering({ .x = -10.0, .y = -10.0 }, { .x = 10.0, .y = 10.0 }, 0.5);
}

// A 4 m x 2 m outline about base_link.
auto test_footprint() -> costmap::Footprint
{
  return { .outline = { { .x = 2.0, .y = 1.0 }, { .x = -2.0, .y = 1.0 }, { .x = -2.0, .y = -1.0 }, { .x = 2.0, .y = -1.0 } } };
}

constexpr LearnedGroundParams test_params{ .grip_spread = 0.2, .drag_spread = 0.5, .least_presence = 0.05 };

auto learned() -> LearnedGround { return { test_grid(), test_footprint(), test_params }; }

auto grip_reading(double value, double tolerance, std::uint64_t sequence = 1) -> GroundReading
{
  return { .sequence = sequence,
    .pose = { .x = 0.0, .y = 0.0, .yaw = 0.0 },
    .position_tolerance = 0.0,
    .property = GroundProperty::grip,
    .value = value,
    .tolerance = tolerance,
    .least = false };
}

auto uniform_grip(double grip, double confidence) -> costmap::GroundSource
{
  return [=](double, double) { return GroundSample{ .grip = Estimate{ .value = grip, .confidence = confidence } }; };
}

const GroundMap no_map{};
}// namespace

TEST_CASE("LearnedGround: with no reading it knows nothing", "[costmap][learned_ground]")
{
  const auto sample = learned().sample(0.0, 0.0);
  CHECK_FALSE(sample.grip.has_value());
  CHECK_FALSE(sample.drag.has_value());
  CHECK_FALSE(sample.grade_east.has_value());
}

TEST_CASE("LearnedGround: a reading lands on the cells under the outline", "[costmap][learned_ground]")
{
  auto ground = learned();
  ground.add(grip_reading(0.3, 0.1), no_map);
  const auto under = ground.sample(1.5, 0.5);
  REQUIRE(under.grip.has_value());
  CHECK(under.grip->value == Approx(0.3));
  CHECK_FALSE(ground.sample(3.0, 0.0).grip.has_value());
  CHECK_FALSE(ground.sample(0.0, 1.6).grip.has_value());
  CHECK_FALSE(ground.sample(0.0, 0.0).drag.has_value());
}

TEST_CASE("LearnedGround: the outline turns with the heading of the pose", "[costmap][learned_ground]")
{
  auto ground = learned();
  auto reading = grip_reading(0.3, 0.1);
  reading.pose.yaw = std::numbers::pi / 2.0;
  ground.add(reading, no_map);
  CHECK(ground.sample(0.0, 1.8).grip.has_value());
  CHECK_FALSE(ground.sample(1.8, 0.0).grip.has_value());
}

TEST_CASE("LearnedGround: a spread equal to the reference spread gives even odds", "[costmap][learned_ground]")
{
  auto ground = learned();
  ground.add(grip_reading(0.3, test_params.grip_spread), no_map);
  CHECK(ground.sample(0.0, 0.0).grip->confidence == Approx(0.5));
}

TEST_CASE("LearnedGround: half the reference spread gives four to one odds", "[costmap][learned_ground]")
{
  auto ground = learned();
  ground.add(grip_reading(0.3, 0.5 * test_params.grip_spread), no_map);
  CHECK(ground.sample(0.0, 0.0).grip->confidence == Approx(0.8));
}

TEST_CASE("LearnedGround: a drag reading uses the drag reference spread", "[costmap][learned_ground]")
{
  auto ground = learned();
  auto reading = grip_reading(2.0, test_params.drag_spread);
  reading.property = GroundProperty::drag;
  ground.add(reading, no_map);
  const auto sample = ground.sample(0.0, 0.0);
  REQUIRE(sample.drag.has_value());
  CHECK(sample.drag->value == Approx(2.0));
  CHECK(sample.drag->confidence == Approx(0.5));
  CHECK_FALSE(sample.grip.has_value());
}

TEST_CASE("LearnedGround: the position tolerance lowers the confidence near the outline", "[costmap][learned_ground]")
{
  auto ground = learned();
  auto reading = grip_reading(0.3, 0.05);
  reading.position_tolerance = 0.5;
  ground.add(reading, no_map);
  const double middle = ground.sample(0.25, 0.25).grip->confidence;
  const double edge = ground.sample(0.25, 0.75).grip->confidence;
  const auto outside = ground.sample(0.25, 1.25).grip;
  CHECK(middle > edge);
  REQUIRE(outside.has_value());
  CHECK(edge > outside->confidence);
  CHECK_FALSE(ground.sample(0.25, 3.25).grip.has_value());
}

TEST_CASE("LearnedGround: readings of one pass over a cell count once", "[costmap][learned_ground]")
{
  auto ground = learned();
  for (std::uint64_t sequence = 1; sequence <= 10; ++sequence) {
    ground.add(grip_reading(0.3, test_params.grip_spread, sequence), no_map);
  }
  CHECK(ground.sample(0.0, 0.0).grip->confidence == Approx(0.5));
}

TEST_CASE("LearnedGround: the best reading of a pass counts", "[costmap][learned_ground]")
{
  auto ground = learned();
  ground.add(grip_reading(0.5, 0.4, 1), no_map);
  ground.add(grip_reading(0.3, 0.1, 2), no_map);
  ground.add(grip_reading(0.6, 0.3, 3), no_map);
  const auto grip = ground.sample(0.0, 0.0).grip;
  CHECK(grip->value == Approx(0.3));
  CHECK(grip->confidence == Approx(0.8));
}

TEST_CASE("LearnedGround: passes fuse by their spreads", "[costmap][learned_ground]")
{
  auto ground = learned();
  ground.add(grip_reading(0.4, test_params.grip_spread, 1), no_map);
  ground.add(grip_reading(0.8, test_params.grip_spread, 40), no_map);
  const auto grip = ground.sample(0.0, 0.0).grip;
  CHECK(grip->value == Approx(0.6));
  CHECK(grip->confidence == Approx(2.0 / 3.0));
}

TEST_CASE("LearnedGround: a least grip applies where the map's grip is below it", "[costmap][learned_ground]")
{
  GroundMap map;
  map.set_source("surface", uniform_grip(0.3, 0.6));
  auto ground = learned();
  auto reading = grip_reading(0.6, 0.1);
  reading.least = true;
  CHECK(ground.add(reading, map).has_value());
  CHECK(ground.sample(0.0, 0.0).grip->value == Approx(0.6));
}

TEST_CASE("LearnedGround: a least grip that the map's grip meets changes nothing", "[costmap][learned_ground]")
{
  GroundMap map;
  map.set_source("surface", uniform_grip(1.0, 0.6));
  auto ground = learned();
  auto reading = grip_reading(0.6, 0.1);
  reading.least = true;
  CHECK_FALSE(ground.add(reading, map).has_value());
  CHECK_FALSE(ground.sample(0.0, 0.0).grip.has_value());
}

TEST_CASE("LearnedGround: add gives the area of the cells that changed", "[costmap][learned_ground]")
{
  auto ground = learned();
  auto reading = grip_reading(0.3, 0.1);
  reading.pose.x = 5.0;
  const auto area = ground.add(reading, no_map);
  REQUIRE(area.has_value());
  CHECK(area->lower_left.x <= 3.0);
  CHECK(area->upper_right.x >= 7.0);
  CHECK(area->lower_left.y <= -1.0);
  CHECK(area->upper_right.y >= 1.0);
  CHECK(area->upper_right.x <= 7.5);
}

TEST_CASE("LearnedGround: a reading off the grid changes nothing", "[costmap][learned_ground]")
{
  auto ground = learned();
  auto reading = grip_reading(0.3, 0.1);
  reading.pose.x = 50.0;
  CHECK_FALSE(ground.add(reading, no_map).has_value());
}

TEST_CASE("LearnedGround: as a source it fuses with the map's other sources", "[costmap][learned_ground]")
{
  auto ground = std::make_shared<LearnedGround>(learned());
  ground->add(grip_reading(0.3, 0.05), no_map);
  GroundMap map;
  map.set_source("surface", uniform_grip(1.0, 0.6));
  map.set_source("learned", costmap::learned_source(ground));
  const auto grip = map.at(0.0, 0.0).grip;
  CHECK(grip.value < 0.45);
  CHECK(map.at(8.0, 8.0).grip.value == Approx(1.0));
}

TEST_CASE("LearnedGround: it forgets the cells beyond a distance, and keeps the others", "[costmap][learned_ground]")
{
  auto ground = learned();
  auto far = grip_reading(0.2, 0.02, 1);
  far.pose.x = 7.0;
  ground.add(far, no_map);
  ground.add(grip_reading(0.3, 0.02, 10), no_map);

  ground.forget_beyond({ .x = 0.0, .y = 0.0 }, 4.0);

  CHECK_FALSE(ground.sample(7.0, 0.0).grip.has_value());
  CHECK(ground.sample(0.0, 0.0).grip.has_value());
}
