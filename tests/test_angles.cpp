#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <numbers>

#include "control/angles.hpp"

using Catch::Approx;
using std::numbers::pi;

TEST_CASE("wrap_angle maps any angle into [-pi, pi]", "[angles]")
{
  CHECK(control::wrap_angle(0.0) == Approx(0.0));
  CHECK(control::wrap_angle(3.0 * pi / 2.0) == Approx(-pi / 2.0));
  CHECK(control::wrap_angle(-3.0 * pi / 2.0) == Approx(pi / 2.0));
  CHECK(control::wrap_angle(10.0 * pi + 0.25) == Approx(0.25));
}

TEST_CASE("unwrap_near chooses the equivalent angle closest to the reference", "[angles]")
{
  CHECK(control::unwrap_near(-pi + 0.1, pi - 0.1) == Approx(pi + 0.1));
  CHECK(control::unwrap_near(0.2, 4.0 * pi) == Approx(4.0 * pi + 0.2));
  CHECK(control::unwrap_near(0.5, 0.0) == Approx(0.5));
}
