#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <numbers>

#include "control/chassis.hpp"
#include "control/latest_value_adapter.hpp"

using Catch::Approx;
using control::GnssFix;
using control::GnssReading;
using control::LatestValueAdapter;
using control::Reading;

namespace {
auto fix_at(double x, double y, double stamp) -> GnssReading
{
  return GnssReading{ .x = x,
    .y = y,
    .velocity_east = 0.0,
    .velocity_north = 0.0,
    .fix = GnssFix::rtk_fixed,
    .position_deviation = 0.02,
    .velocity_deviation = 0.05,
    .stamp = stamp };
}

auto heading(double yaw, double deviation = 0.0) -> Reading
{
  return Reading{ .value = yaw, .standard_deviation = deviation, .measured_at = 0.0 };
}
}// namespace

TEST_CASE("The adapter gives no estimate before the first fix", "[estimate][adapter]")
{
  const LatestValueAdapter adapter{ control::pose_at(1.0, 0.0, 2.0) };
  CHECK_FALSE(adapter.estimate(heading(0.0), std::nullopt).has_value());
}

TEST_CASE("The adapter gives the position of base_link: the fix less the antenna's lever arm on the heading",
  "[estimate][adapter]")
{
  LatestValueAdapter adapter{ control::pose_at(1.0, 0.0, 2.0) };
  adapter.receive(fix_at(10.0, 6.0, 0.4));

  const auto estimate = adapter.estimate(heading(std::numbers::pi / 2.0), std::nullopt);
  REQUIRE(estimate.has_value());
  CHECK(estimate->state.x == Approx(10.0));
  CHECK(estimate->state.y == Approx(5.0));
  CHECK(estimate->state.yaw == Approx(std::numbers::pi / 2.0));
  CHECK(estimate->valid_at == 0.4);
  CHECK(estimate->position_source == control::PositionSource::rtk_fixed);
  CHECK(estimate->status.position == control::EstimateStatus::aligned);
}

TEST_CASE("The speed is the velocity of base_link along the heading, negative in reverse", "[estimate][adapter]")
{
  LatestValueAdapter adapter{ control::pose_at(0.0, 0.0, 0.0) };
  auto fix = fix_at(0.0, 0.0, 0.0);
  fix.velocity_east = -2.0;
  fix.velocity_north = 0.3;
  adapter.receive(fix);

  const auto estimate = adapter.estimate(heading(0.0), std::nullopt);
  REQUIRE(estimate.has_value());
  CHECK(estimate->state.speed == Approx(-2.0));
}

TEST_CASE("The adapter removes the antenna's motion from the turn of the vehicle", "[estimate][adapter]")
{
  // The antenna is 1 m to the left of base_link: a turn to the left at 0.5 rad/s moves it backward at 0.5 m/s.
  LatestValueAdapter adapter{ control::pose_at(0.0, 1.0, 0.0) };
  auto fix = fix_at(0.0, 1.0, 0.0);
  fix.velocity_east = 2.5;
  adapter.receive(fix);

  const auto estimate = adapter.estimate(heading(0.0), 0.5);
  REQUIRE(estimate.has_value());
  CHECK(estimate->state.speed == Approx(3.0));
}

TEST_CASE("The covariance of the position adds the heading's deviation over the lever arm", "[estimate][adapter]")
{
  LatestValueAdapter adapter{ control::pose_at(2.0, 0.0, 0.0) };
  adapter.receive(fix_at(2.0, 0.0, 0.0));

  const auto estimate = adapter.estimate(heading(0.0, 0.01), std::nullopt);
  REQUIRE(estimate.has_value());
  CHECK(estimate->pose_covariance(0, 0) == Approx(0.02 * 0.02));
  CHECK(estimate->pose_covariance(1, 1) == Approx(0.02 * 0.02 + 0.02 * 0.02));
  CHECK(estimate->pose_covariance(2, 2) == Approx(0.01 * 0.01));
  // A heading error to the left moves the antenna to the left, and the estimate of base_link to the right.
  CHECK(estimate->pose_covariance(1, 2) == Approx(-2.0 * 0.01 * 0.01));
  CHECK(estimate->speed_variance == Approx(0.05 * 0.05));
}

TEST_CASE("The adapter keeps the newest fix by its stamp", "[estimate][adapter]")
{
  LatestValueAdapter adapter{ control::pose_at(0.0, 0.0, 0.0) };
  adapter.receive(fix_at(2.0, 0.0, 0.2));
  adapter.receive(fix_at(1.0, 0.0, 0.1));

  const auto estimate = adapter.estimate(heading(0.0), std::nullopt);
  REQUIRE(estimate.has_value());
  CHECK(estimate->state.x == 2.0);
}

TEST_CASE("The position source follows the kind of fix", "[estimate][adapter]")
{
  LatestValueAdapter adapter{ control::pose_at(0.0, 0.0, 0.0) };
  auto fix = fix_at(0.0, 0.0, 0.0);
  fix.fix = GnssFix::code_only;
  adapter.receive(fix);

  const auto estimate = adapter.estimate(heading(0.0), std::nullopt);
  REQUIRE(estimate.has_value());
  CHECK(estimate->position_source == control::PositionSource::code_only);
}
