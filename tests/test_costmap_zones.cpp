#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <numbers>
#include <vector>

#include "costmap/zones.hpp"

using Catch::Approx;
using costmap::Footprint;
using costmap::Point;
using costmap::Pose;
using costmap::Zone;
using costmap::ZoneKind;

namespace {
auto rectangle(double min_x, double min_y, double max_x, double max_y) -> std::vector<Point>
{
  return { { min_x, min_y }, { max_x, min_y }, { max_x, max_y }, { min_x, max_y } };
}

auto keep_out(std::vector<Point> boundary) -> Zone { return { "out", ZoneKind::keep_out, std::move(boundary) }; }
auto keep_in(std::vector<Point> boundary) -> Zone { return { "in", ZoneKind::keep_in, std::move(boundary) }; }

// 4 m long, from 1 m behind base_link to 3 m ahead of it, and 2 m wide.
const Footprint vehicle{ rectangle(-1.0, -1.0, 3.0, 1.0) };

auto eastward(double from_x, double to_x) -> std::vector<Pose>
{
  std::vector<Pose> poses;
  for (double x = from_x; x <= to_x + 1e-9; x += 0.25) { poses.push_back({ x, 0.0, 0.0 }); }
  return poses;
}
}// namespace

TEST_CASE("Zones: with no zones, all ground is allowed", "[zones]")
{
  CHECK(std::isinf(costmap::clearance({}, { 3.0, 4.0 })));
  CHECK_FALSE(costmap::broken_zone({}, vehicle, { 0.0, 0.0, 0.0 }).has_value());
}

TEST_CASE("Zones: the clearance of a keep-out zone is positive outside it and negative inside", "[zones]")
{
  const std::vector zones{ keep_out(rectangle(10.0, -5.0, 20.0, 5.0)) };
  CHECK(costmap::clearance(zones, { 7.0, 0.0 }) == Approx(3.0));
  CHECK(costmap::clearance(zones, { 12.0, 0.0 }) == Approx(-2.0));
}

TEST_CASE("Zones: the clearance of a keep-in zone is positive inside it and negative outside", "[zones]")
{
  const std::vector zones{ keep_in(rectangle(0.0, 0.0, 20.0, 20.0)) };
  CHECK(costmap::clearance(zones, { 2.0, 10.0 }) == Approx(2.0));
  CHECK(costmap::clearance(zones, { -3.0, 10.0 }) == Approx(-3.0));
}

TEST_CASE("Zones: ground inside either of two keep-in zones is allowed", "[zones]")
{
  const std::vector zones{ keep_in(rectangle(0.0, 0.0, 10.0, 10.0)), keep_in(rectangle(5.0, 0.0, 30.0, 10.0)) };
  CHECK(costmap::clearance(zones, { 2.0, 5.0 }) > 0.0);
  CHECK(costmap::clearance(zones, { 25.0, 5.0 }) > 0.0);
  CHECK(costmap::clearance(zones, { 35.0, 5.0 }) < 0.0);
}

TEST_CASE("Zones: a keep-out zone wins inside a keep-in zone", "[zones]")
{
  const std::vector zones{ keep_in(rectangle(0.0, 0.0, 40.0, 40.0)), keep_out(rectangle(10.0, 10.0, 20.0, 20.0)) };
  CHECK(costmap::clearance(zones, { 15.0, 15.0 }) < 0.0);
  CHECK(costmap::clearance(zones, { 30.0, 30.0 }) > 0.0);
}

TEST_CASE("Zones: the nose of the vehicle breaks a keep-out zone before base_link reaches it", "[zones]")
{
  const std::vector zones{ keep_out(rectangle(10.0, -5.0, 20.0, 5.0)) };
  CHECK_FALSE(costmap::broken_zone(zones, vehicle, { 6.9, 0.0, 0.0 }).has_value());
  CHECK(costmap::broken_zone(zones, vehicle, { 7.1, 0.0, 0.0 }) == ZoneKind::keep_out);
  // Facing away, only the tail is near.
  CHECK_FALSE(costmap::broken_zone(zones, vehicle, { 8.9, 0.0, std::numbers::pi }).has_value());
}

TEST_CASE("Zones: the margin keeps the outline farther from the edge", "[zones]")
{
  const std::vector zones{ keep_out(rectangle(10.0, -5.0, 20.0, 5.0)) };
  CHECK(costmap::broken_zone(zones, vehicle, { 6.1, 0.0, 0.0 }, 1.0) == ZoneKind::keep_out);
  CHECK_FALSE(costmap::broken_zone(zones, vehicle, { 5.9, 0.0, 0.0 }, 1.0).has_value());
}

TEST_CASE("Zones: a keep-out zone smaller than the vehicle breaks under it", "[zones]")
{
  const std::vector zones{ keep_out(rectangle(1.4, -0.1, 1.6, 0.1)) };
  CHECK(costmap::broken_zone(zones, vehicle, { 0.0, 0.0, 0.0 }) == ZoneKind::keep_out);
}

TEST_CASE("Zones: a thin keep-out zone across the vehicle breaks with no corner under it", "[zones]")
{
  const std::vector zones{ keep_out(rectangle(1.499, -9.0, 1.501, 9.0)) };
  CHECK(costmap::broken_zone(zones, vehicle, { 0.0, 0.0, 0.0 }) == ZoneKind::keep_out);
}

TEST_CASE("Zones: a vehicle inside a large keep-out zone breaks it", "[zones]")
{
  const std::vector zones{ keep_out(rectangle(-50.0, -50.0, 50.0, 50.0)) };
  CHECK(costmap::broken_zone(zones, vehicle, { 0.0, 0.0, 0.0 }) == ZoneKind::keep_out);
}

TEST_CASE("Zones: a vehicle whose nose leaves the keep-in zone breaks it", "[zones]")
{
  const std::vector zones{ keep_in(rectangle(0.0, -10.0, 20.0, 10.0)) };
  CHECK_FALSE(costmap::broken_zone(zones, vehicle, { 16.9, 0.0, 0.0 }).has_value());
  CHECK(costmap::broken_zone(zones, vehicle, { 17.1, 0.0, 0.0 }) == ZoneKind::keep_in);
}

TEST_CASE("Zones: a notch of the keep-in boundary under the vehicle breaks it", "[zones]")
{
  // The notch is a narrow slot from the south edge up to (10, 0), between the corners of the outline.
  const std::vector zones{ keep_in(
    { { 0.0, -10.0 }, { 9.98, -10.0 }, { 10.0, 0.0 }, { 10.02, -10.0 }, { 20.0, -10.0 }, { 20.0, 10.0 }, { 0.0, 10.0 } }) };
  CHECK(costmap::broken_zone(zones, vehicle, { 9.0, 0.0, 0.0 }) == ZoneKind::keep_in);
}

TEST_CASE("Zones: a path into a keep-out zone breaks it where the nose reaches the margin", "[zones]")
{
  const std::vector zones{ keep_out(rectangle(20.0, -5.0, 30.0, 5.0)) };
  const auto check = costmap::check_path(zones, vehicle, eastward(0.0, 40.0), 1.0);
  REQUIRE(check.entry.has_value());
  CHECK(check.entry->distance == Approx(16.0).margin(0.26));
  CHECK(check.entry->kind == ZoneKind::keep_out);
  CHECK(check.clear_from == 0);
}

TEST_CASE("Zones: a path that starts in a zone may leave it", "[zones]")
{
  const std::vector zones{ keep_out(rectangle(-10.0, -5.0, 5.0, 5.0)) };
  const auto check = costmap::check_path(zones, vehicle, eastward(0.0, 40.0), 1.0);
  CHECK_FALSE(check.entry.has_value());
  CHECK(check.clear_from > 0);
}

TEST_CASE("Zones: a path that leaves a zone may not enter another one", "[zones]")
{
  const std::vector zones{ keep_out(rectangle(-10.0, -5.0, 5.0, 5.0)), keep_out(rectangle(20.0, -5.0, 30.0, 5.0)) };
  const auto check = costmap::check_path(zones, vehicle, eastward(0.0, 40.0), 1.0);
  REQUIRE(check.entry.has_value());
  CHECK(check.entry->distance == Approx(16.0).margin(0.26));
}

TEST_CASE("Zones: a path that never leaves its zone breaks it at the start", "[zones]")
{
  const std::vector zones{ keep_out(rectangle(-50.0, -5.0, 90.0, 5.0)) };
  const auto check = costmap::check_path(zones, vehicle, eastward(0.0, 40.0), 1.0);
  REQUIRE(check.entry.has_value());
  CHECK(check.entry->distance == 0.0);
}

TEST_CASE("Zones: a path that starts within the margin of a zone may not go through the zone", "[zones]")
{
  const std::vector zones{ keep_out(rectangle(3.5, -5.0, 10.0, 5.0)) };
  const auto check = costmap::check_path(zones, vehicle, eastward(0.0, 40.0), 1.0);
  REQUIRE(check.entry.has_value());
  CHECK(check.entry->distance == Approx(0.75).margin(0.26));
}

TEST_CASE("Zones: a simple polygon has an area and no edges that cross", "[zones]")
{
  CHECK(costmap::is_simple_polygon(rectangle(0.0, 0.0, 1.0, 1.0)));
  CHECK_FALSE(costmap::is_simple_polygon(std::vector<Point>{ { 0.0, 0.0 }, { 1.0, 0.0 } }));
  CHECK_FALSE(costmap::is_simple_polygon(std::vector<Point>{ { 0.0, 0.0 }, { 1.0, 0.0 }, { 2.0, 0.0 } }));
  CHECK_FALSE(costmap::is_simple_polygon(std::vector<Point>{ { 0.0, 0.0 }, { 2.0, 2.0 }, { 2.0, 0.0 }, { 0.0, 2.0 } }));
}
