#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "costmap/sensed_ground.hpp"

using Catch::Approx;
using costmap::GridGeometry;
using costmap::SensedGround;

namespace {
const auto window = GridGeometry::around({}, 20.0, 0.5);

// Grip 0.3 everywhere, with confidence 0.6, sensed out to `range`.
auto sensed_to(double range) -> SensedGround
{
  costmap::GroundMap sensor;
  sensor.set_source("grip", [](double, double) {
    return costmap::GroundSample{ .grip = costmap::Estimate{ .value = 0.3, .confidence = 0.6 } };
  });
  return { sensor, range, window.widened(costmap::lattice_range) };
}
}// namespace

TEST_CASE("Sensed ground: it knows the ground within its range only, and only what the sensor measures",
  "[costmap][sensed_ground]")
{
  auto ground = sensed_to(5.0);

  (void)ground.sense({}, window);

  REQUIRE(ground.sample(4.0, 0.0).grip.has_value());
  CHECK(ground.sample(4.0, 0.0).grip->value == Approx(0.3));
  CHECK_FALSE(ground.sample(4.0, 0.0).drag.has_value());
  CHECK_FALSE(ground.sample(6.0, 0.0).grip.has_value());
}

TEST_CASE("Sensed ground: ground out of the range stays known while it is on the window", "[costmap][sensed_ground]")
{
  auto ground = sensed_to(5.0);
  (void)ground.sense({}, window);

  (void)ground.sense({ .x = 8.0, .y = 0.0 }, window.recentered({ .x = 8.0, .y = 0.0 }));
  CHECK(ground.sample(0.0, 0.0).grip.has_value());

  (void)ground.sense({ .x = 14.0, .y = 0.0 }, window.recentered({ .x = 14.0, .y = 0.0 }));
  CHECK_FALSE(ground.sample(0.0, 0.0).grip.has_value());
}

TEST_CASE("Sensed ground: it reports each cell once, when it comes into the range", "[costmap][sensed_ground]")
{
  auto ground = sensed_to(5.0);

  const auto first = ground.sense({}, window);
  const auto still = ground.sense({}, window);
  const auto moved = ground.sense({ .x = 0.5, .y = 0.0 }, window);

  CHECK(first.size() > 250);
  CHECK(still.empty());
  CHECK(moved.size() > 10);
  CHECK(moved.size() < 30);
}
