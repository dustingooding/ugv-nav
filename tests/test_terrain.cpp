#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <numbers>

#include "control/terrain.hpp"

using Catch::Approx;

namespace {
const control::Terrain bumpy{ .grade_east = 0.03,
  .grade_north = -0.02,
  .hills = { { .x = 10.0, .y = 5.0, .height = 6.0, .radius = 8.0 }, { .x = -15.0, .y = 0.0, .height = -3.0, .radius = 5.0 } } };
}// namespace

TEST_CASE("Terrain: default terrain is flat at zero height", "[terrain]")
{
  const control::Terrain flat{};

  CHECK(flat.height(12.0, -40.0) == 0.0);
  CHECK(flat.gradient(12.0, -40.0).east == 0.0);
  CHECK(flat.gradient(12.0, -40.0).north == 0.0);
}

TEST_CASE("Terrain: a hill reaches its height at its centre and falls off with distance", "[terrain]")
{
  const control::Terrain hill{ .hills = { { .x = 3.0, .y = 4.0, .height = 5.0, .radius = 10.0 } } };

  CHECK(hill.height(3.0, 4.0) == Approx(5.0));
  CHECK(hill.height(13.0, 4.0) < hill.height(8.0, 4.0));
  CHECK(hill.height(103.0, 4.0) == Approx(0.0).margin(1e-6));
}

TEST_CASE("Terrain: a constant grade rises linearly in its direction", "[terrain]")
{
  const control::Terrain incline{ .grade_east = 0.1 };

  CHECK(incline.height(20.0, 7.0) == Approx(2.0));
  CHECK(incline.height(-20.0, 7.0) == Approx(-2.0));
}

TEST_CASE("Terrain: the analytic gradient matches finite differences of the height", "[terrain]")
{
  constexpr double h = 1e-5;
  for (const auto [x, y] : { std::pair{ 0.0, 0.0 }, { 12.0, 9.0 }, { -13.0, 2.0 }, { 4.0, -6.0 } }) {
    const auto gradient = bumpy.gradient(x, y);
    CHECK(gradient.east == Approx((bumpy.height(x + h, y) - bumpy.height(x - h, y)) / (2 * h)).margin(1e-7));
    CHECK(gradient.north == Approx((bumpy.height(x, y + h) - bumpy.height(x, y - h)) / (2 * h)).margin(1e-7));
  }
}

TEST_CASE("Terrain: the slope along a heading is the gradient projected on that heading", "[terrain]")
{
  const control::Terrain incline{ .grade_east = 0.1 };

  CHECK(incline.slope_along(0.0, 0.0, 0.0) == Approx(0.1));
  CHECK(incline.slope_along(0.0, 0.0, std::numbers::pi) == Approx(-0.1));
  CHECK(incline.slope_along(0.0, 0.0, std::numbers::pi / 2.0) == Approx(0.0).margin(1e-12));
}
