#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <numbers>
#include <vector>

#include "control/tipping.hpp"

using Catch::Approx;
using control::Tip;
using control::TippingGeometry;

namespace {
// Wheels at x = 0 and x = 3, y = ±0.8; the center of mass 1 m ahead of the rear axle and 1 m up.
auto box_on_wheels() -> TippingGeometry
{
  control::Chassis chassis;
  chassis.center_of_mass = control::pose_at(1.0, 0.0, 1.0);
  const std::vector<Eigen::Vector2d> wheels{ { 0.0, -0.8 }, { 3.0, -0.8 }, { 3.0, 0.8 }, { 0.0, 0.8 } };
  return control::tipping_geometry(chassis, wheels);
}

auto rise_to(double degrees) -> double { return std::tan(degrees * std::numbers::pi / 180.0); }
}// namespace

TEST_CASE("Tipping: the geometry measures from the center of mass to each support edge", "[tipping]")
{
  const auto geometry = box_on_wheels();
  CHECK(geometry.behind == Approx(1.0));
  CHECK(geometry.ahead == Approx(2.0));
  CHECK(geometry.right == Approx(0.8));
  CHECK(geometry.left == Approx(0.8));
  CHECK(geometry.height == Approx(1.0));
}

TEST_CASE("Tipping: the limits are the slope angles that put the center of mass over an edge", "[tipping]")
{
  const auto limits = box_on_wheels().limits();
  CHECK(limits.uphill == Approx(std::atan(1.0)));
  CHECK(limits.downhill == Approx(std::atan(2.0)));
  CHECK(limits.sideways == Approx(std::atan(0.8)));
}

TEST_CASE("Tipping: level ground tips nothing", "[tipping]")
{
  CHECK_FALSE(control::tips_over(box_on_wheels(), { .east = 0.0, .north = 0.0 }, 0.0).has_value());
}

TEST_CASE("Tipping: facing up a slope past the uphill limit tips backward", "[tipping]")
{
  CHECK(control::tips_over(box_on_wheels(), { .east = rise_to(46.0), .north = 0.0 }, 0.0) == Tip::backward);
  CHECK_FALSE(control::tips_over(box_on_wheels(), { .east = rise_to(44.0), .north = 0.0 }, 0.0).has_value());
}

TEST_CASE("Tipping: facing down a slope past the downhill limit tips forward", "[tipping]")
{
  CHECK(control::tips_over(box_on_wheels(), { .east = rise_to(64.0), .north = 0.0 }, std::numbers::pi) == Tip::forward);
  CHECK_FALSE(control::tips_over(box_on_wheels(), { .east = rise_to(62.0), .north = 0.0 }, std::numbers::pi).has_value());
}

TEST_CASE("Tipping: across a slope past the sideways limit tips sideways", "[tipping]")
{
  CHECK(control::tips_over(box_on_wheels(), { .east = 0.0, .north = rise_to(40.0) }, 0.0) == Tip::sideways);
  CHECK_FALSE(control::tips_over(box_on_wheels(), { .east = 0.0, .north = rise_to(38.0) }, 0.0).has_value());
}

TEST_CASE("Tipping: the support polygon of axles is the four wheel contacts", "[tipping]")
{
  const control::Axles axles;
  const auto support = control::support_polygon(axles);
  REQUIRE(support.size() == 4);
  CHECK(support[0].isApprox(axles.rear_right.translation().head<2>()));
}

TEST_CASE("Tipping: the support polygon of tracks is the corners of their patches", "[tipping]")
{
  const control::Tracks tracks;
  const auto support = control::support_polygon(tracks);
  REQUIRE(support.size() == 4);
  const double half = tracks.contact_length / 2.0;
  CHECK(support[0].isApprox(Eigen::Vector2d{ -half, tracks.right.translation().y() }));
  CHECK(support[2].isApprox(Eigen::Vector2d{ half, tracks.left.translation().y() }));
}
