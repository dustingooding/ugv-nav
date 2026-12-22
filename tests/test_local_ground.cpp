#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>

#include "control/local_ground.hpp"

namespace {

// A vehicle heading east at (10, 2), on a slope that rises 0.08 to the east and 0.03 to the north.
auto on_slope(double change_per_meter, double trend_deviation = 0.0) -> control::StateEstimate
{
  auto estimate = control::exact_estimate({ .x = 10.0, .y = 2.0, .yaw = 0.0, .speed = 3.0 }, 1.0);
  estimate.slope = control::GroundSlope{ .east = 0.08, .north = 0.03 };
  estimate.slope_trend =
    control::SlopeTrend{ .change_per_meter = change_per_meter, .standard_deviation = trend_deviation };
  return estimate;
}

}// namespace

TEST_CASE("Local ground: the model gets the plane of the estimated slope and no map", "[local_ground]")
{
  const auto ground = control::local_ground(on_slope(0.0), {});

  CHECK(ground.terrain.grade_east == 0.08);
  CHECK(ground.terrain.grade_north == 0.03);
  CHECK(ground.terrain.hills.empty());
  CHECK(ground.terrain.samples == nullptr);
}

TEST_CASE("Local ground: a controller that does not predict terrain gets level ground", "[local_ground]")
{
  const auto ground = control::local_ground(on_slope(-0.01), { .terrain_aware = false });

  CHECK(ground.terrain == control::Terrain{});
  CHECK(ground.grade_trend.change_per_meter == 0.0);
}

TEST_CASE("Local ground: an estimate without a slope gives level ground", "[local_ground]")
{
  auto estimate = on_slope(-0.01);
  estimate.slope.reset();

  const auto ground = control::local_ground(estimate, {});

  CHECK(ground.terrain == control::Terrain{});
  CHECK(ground.grade_trend.change_per_meter == 0.0);
}

TEST_CASE("Local ground: a trend toward level runs from the vehicle as far as level", "[local_ground]")
{
  const auto ground = control::local_ground(on_slope(-0.02), {});

  CHECK(ground.grade_trend.x == 10.0);
  CHECK(ground.grade_trend.y == 2.0);
  CHECK(ground.grade_trend.yaw == 0.0);
  CHECK(ground.grade_trend.change_per_meter == -0.02);
  CHECK(ground.grade_trend.extent == Catch::Approx(4.0));
}

TEST_CASE("Local ground: a trend away from level is not followed", "[local_ground]")
{
  const auto ground = control::local_ground(on_slope(0.02), {});

  CHECK(ground.grade_trend.change_per_meter == 0.0);
}

TEST_CASE("Local ground: the trend is not followed when the option is off", "[local_ground]")
{
  const auto ground = control::local_ground(on_slope(-0.02), { .follow_grade_trend = false });

  CHECK(ground.grade_trend.change_per_meter == 0.0);
}

TEST_CASE("Local ground: a trend that is not larger than its standard deviation is not followed", "[local_ground]")
{
  const auto ground = control::local_ground(on_slope(-0.02, 0.02), {});

  CHECK(ground.grade_trend.change_per_meter == 0.0);
}

TEST_CASE("Local ground: an estimate without a trend gives the plane only", "[local_ground]")
{
  auto estimate = on_slope(-0.02);
  estimate.slope_trend.reset();

  const auto ground = control::local_ground(estimate, {});

  CHECK(ground.terrain.grade_east == 0.08);
  CHECK(ground.grade_trend.change_per_meter == 0.0);
}
