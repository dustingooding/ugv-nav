#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <atomic>
#include <cmath>

#include "costmap/costmap.hpp"
#include "costmap/search.hpp"

using costmap::Costmap;
using costmap::Estimate;
using costmap::GridGeometry;
using costmap::Point;

namespace {
const costmap::CostmapParams params{};
const costmap::Footprint square{ .outline = { { -0.5, -0.5 }, { 0.5, -0.5 }, { 0.5, 0.5 }, { -0.5, 0.5 } } };

// 100 m by 100 m of 0.5 m cells.
auto small_area() -> GridGeometry { return GridGeometry::covering({ .x = -50, .y = -50 }, { .x = 50, .y = 50 }, 0.5); }
// The same cells and more: 300 m by 200 m.
auto wide_area() -> GridGeometry { return GridGeometry::covering({ .x = -100, .y = -75 }, { .x = 200, .y = 125 }, 0.5); }

// A cost that changes from cell to cell, with a lethal post each 40 m.
auto ground(Point center) -> Estimate
{
  if (std::hypot(std::remainder(center.x, 40.0) - 10.0, std::remainder(center.y, 40.0)) < 1.0) {
    return { .value = costmap::lethal, .confidence = 1.0 };
  }
  return { .value = 50.0 + 40.0 * std::sin(center.x) * std::cos(center.y), .confidence = 0.8 };
}

auto built(const GridGeometry& geometry, int workers = 1) -> Costmap
{
  Costmap map{ geometry, params, square };
  map.set_layer("ground", ground);
  map.rebuild(workers);
  return map;
}

// The strip of 20 m on each side of the x axis.
auto near_x_axis(Point lower_left, Point upper_right) -> bool { return lower_left.y < 20.0 and upper_right.y > -20.0; }
}// namespace

TEST_CASE("A costmap built with several workers equals one built with one", "[costmap][cover]")
{
  CHECK(built(wide_area(), 4).nav2_values() == built(wide_area()).nav2_values());
}

TEST_CASE("A costmap that covers a wider area equals one built there", "[costmap][cover]")
{
  auto map = built(small_area());

  map.cover(wide_area(), {}, 4);

  CHECK(map.geometry() == wide_area());
  CHECK(map.nav2_values() == built(wide_area()).nav2_values());
}

TEST_CASE("A costmap that covers a wider area samples only the new cells", "[costmap][cover]")
{
  std::atomic<std::size_t> calls{ 0 };
  Costmap map{ small_area(), params, square };
  map.set_layer("ground", [&](Point center) {
    ++calls;
    return ground(center);
  });
  map.rebuild();
  calls = 0;

  map.cover(wide_area(), {}, 4);

  CHECK(calls == wide_area().cell_count() - small_area().cell_count());
}

TEST_CASE("A costmap of a strip knows the cells of the strip", "[costmap][cover]")
{
  auto map = built(small_area());

  map.cover(wide_area(), near_x_axis);

  const auto whole = built(wide_area());
  CHECK(map.nav2_value(150.0, 5.0) == whole.nav2_value(150.0, 5.0));
  CHECK(map.nav2_value(-90.0, -15.0) == whole.nav2_value(-90.0, -15.0));
}

TEST_CASE("A costmap of a strip has no information past it, and the vehicle does not go there", "[costmap][cover]")
{
  auto map = built(small_area());

  map.cover(wide_area(), near_x_axis);

  CHECK(map.nav2_value(150.0, 100.0) == costmap::no_information);
  CHECK(map.at(150.0, 100.0)->value >= costmap::inscribed);
  CHECK(map.at(150.0, 100.0)->confidence == 0.0);
}

TEST_CASE("Route search on a costmap of a strip stays on the strip", "[costmap][cover]")
{
  Costmap map{ wide_area(), params, square };
  // A wall that crosses the strip, with a way around it only past the strip.
  map.set_layer("ground", [](Point center) {
    const bool wall = std::abs(center.x - 30.0) < 1.0 and std::abs(center.y) < 60.0;
    return Estimate{ .value = wall ? costmap::lethal : 0.0, .confidence = 1.0 };
  });
  map.rebuild();
  const costmap::SearchParams search{ .turning_radius = 3.0 };
  REQUIRE(costmap::search_path(map, { .x = 0.0, .y = 0.0, .yaw = 0.0 }, { .x = 60.0, .y = 0.0 }, search));

  map.cover(wide_area(), near_x_axis);

  CHECK_FALSE(costmap::search_path(map, { .x = 0.0, .y = 0.0, .yaw = 0.0 }, { .x = 60.0, .y = 0.0 }, search));
}

TEST_CASE("A long strip needs memory for the strip and not for the box around it", "[costmap][cover]")
{
  // 40 km by 40 km has 6.4 billion cells.
  const auto huge = GridGeometry::covering({ .x = -50, .y = -50 }, { .x = 39950, .y = 39950 }, 0.5);
  auto map = built(small_area());

  map.cover(huge, [](Point lower_left, Point upper_right) {
    return lower_left.y < 20.0 and upper_right.y > -20.0 and lower_left.x < 1000.0;
  });

  CHECK(map.at(900.0, 0.0)->confidence > 0.0);
  CHECK(map.cells_held() < 1'000'000);
}

TEST_CASE("The nav2 values of blocks of cells show the highest cost in each block", "[costmap][cover]")
{
  const auto map = built(small_area());

  const auto blocks = map.nav2_values(4);

  CHECK(blocks.size() == 50 * 50);
  CHECK(std::ranges::max(blocks) == costmap::lethal);
  const auto near_post = static_cast<std::size_t>(25 * 50 + 30);// x from 10 m, y from 0 m
  CHECK(blocks[near_post] == costmap::lethal);
}

TEST_CASE("The nav2 values of blocks have no information where the map holds no cell", "[costmap][cover]")
{
  auto map = built(small_area());
  map.cover(wide_area(), near_x_axis);

  CHECK(map.nav2_values(4).back() == costmap::no_information);
}
