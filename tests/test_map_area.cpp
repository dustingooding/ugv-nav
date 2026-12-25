#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>

#include "planning/map_area.hpp"

using planning::Leg;
using planning::MapArea;
using Catch::Approx;
using costmap::GridGeometry;
using costmap::Point;

namespace {
const planning::MapAreaParams params{ .margin = 60.0, .clearance = 20.0, .largest_box = 1.0e6 };
const auto home = GridGeometry::covering({ .x = -50, .y = -50 }, { .x = 160, .y = 100 }, 0.5);

auto within(const MapArea& area)
{
  return [&area](Point point) { return area.geometry.cell_at(point.x, point.y).has_value(); };
}

auto widened(const MapArea& now, const std::vector<Leg>& legs) -> std::optional<MapArea>
{
  return planning::wider_area(now, within(now), home, legs, params);
}

auto right_edge(const MapArea& area) -> double
{
  return area.geometry.origin_x + area.geometry.columns * area.geometry.resolution;
}
}// namespace

TEST_CASE("The area of the map stays when it reaches past the route", "[map_area]")
{
  CHECK_FALSE(widened({ .geometry = home, .holds = {} }, { { { 0, 0 }, { 120, 40 } } }));
}

TEST_CASE("The area of the map grows to the margin around a route that leaves it", "[map_area]")
{
  const auto wider = widened({ .geometry = home, .holds = {} }, { { { 0, 0 }, { 400, 0 } } });

  REQUIRE(wider);
  CHECK(right_edge(*wider) >= 460.0);
  CHECK(right_edge(*wider) < 460.0 + 32.0);
  CHECK(wider->geometry.origin_x <= -60.0);
}

TEST_CASE("A wider area keeps the area before, on the same cells", "[map_area]")
{
  const auto wider = widened({ .geometry = home, .holds = {} }, { { { 0, 0 }, { 400, 0 } } });
  const auto widest = widened(*wider, { { { 0, 0 }, { 0, -200 } } });

  REQUIRE(widest);
  CHECK(right_edge(*widest) >= right_edge(*wider));
  const double cells_apart = (widest->geometry.origin_y - home.origin_y) / home.resolution;
  CHECK(cells_apart == Approx(std::round(cells_apart)));
}

TEST_CASE("A route far from the start gets an area of its own", "[map_area]")
{
  const auto far = widened({ .geometry = home, .holds = {} }, { { { 5000, 5000 }, { 5200, 5000 } } });

  REQUIRE(far);
  CHECK(far->geometry.origin_x > 4800.0);
  CHECK_FALSE(far->holds);
}

TEST_CASE("A route in too large a box gets a strip", "[map_area]")
{
  const auto strip = widened({ .geometry = home, .holds = {} }, { { { 0, 0 }, { 3000, 3000 } } });

  REQUIRE(strip);
  REQUIRE(strip->holds);
  CHECK(strip->holds({ .x = 1500, .y = 1500 }, { .x = 1532, .y = 1532 }));
  CHECK(strip->holds({ .x = 1550, .y = 1450 }, { .x = 1582, .y = 1482 }));
  CHECK_FALSE(strip->holds({ .x = 2000, .y = 1000 }, { .x = 2032, .y = 1032 }));
}

TEST_CASE("The legs of a closed route end where they start", "[map_area]")
{
  const auto path =
    control::Path::through_waypoints(
      std::vector<control::Waypoint>{ { 0, 0 }, { 100, 0 }, { 100, 100 }, { 0, 100 } }, control::PathClosure::closed);

  const auto legs = planning::legs_of(path, { .x = -30.0, .y = 0.0 });

  CHECK(legs.front().from == Point{ .x = -30.0, .y = 0.0 });
  CHECK(legs.back().from.y == Approx(100.0).margin(0.5));
  CHECK(legs.back().to.y == Approx(0.0).margin(0.5));
}

TEST_CASE("The legs of a course follow its curve", "[map_area]")
{
  const auto path =
    control::Path::through_waypoints(
      std::vector<control::Waypoint>{ { 0, 0 }, { 1500, 900 }, { 2500, -200 } }, control::PathClosure::open);
  const auto beside = path.sample(2600.0);

  const auto legs = planning::legs_of(path, {});

  CHECK(std::ranges::any_of(
    legs, [&](const Leg& leg) { return std::hypot(leg.from.x - beside.x, leg.from.y - beside.y) < 10.0; }));
}
