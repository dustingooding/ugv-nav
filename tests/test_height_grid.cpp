#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <memory>
#include <vector>

#include "control/terrain.hpp"

using Catch::Approx;

namespace {
// A 2x2 cell with distinct corner heights, 10 m apart, anchored at the origin.
const control::HeightGrid corners{ .origin_x = 0.0,
  .origin_y = 0.0,
  .spacing = 10.0,
  .columns = 2,
  .rows = 2,
  .heights = { 0.0, 1.0, 2.0, 3.0 } };

// A planar east ramp dh/dx = 0.1 sampled over x in [0, 20], y in [0, 10].
auto east_ramp() -> control::HeightGrid
{
  control::HeightGrid grid{ .origin_x = 0.0, .origin_y = 0.0, .spacing = 5.0, .columns = 5, .rows = 3, .heights = {} };
  for (int r = 0; r < grid.rows; ++r) {
    for (int c = 0; c < grid.columns; ++c) { grid.heights.push_back(0.1 * (c * grid.spacing)); }
  }
  return grid;
}
}// namespace

TEST_CASE("HeightGrid: returns the stored height at each sample node", "[height_grid]")
{
  CHECK(corners.height(0.0, 0.0) == Approx(0.0));
  CHECK(corners.height(10.0, 0.0) == Approx(1.0));
  CHECK(corners.height(0.0, 10.0) == Approx(2.0));
  CHECK(corners.height(10.0, 10.0) == Approx(3.0));
}

TEST_CASE("HeightGrid: bilinearly interpolates between nodes", "[height_grid]")
{
  CHECK(corners.height(5.0, 0.0) == Approx(0.5));// between the two south corners
  CHECK(corners.height(0.0, 5.0) == Approx(1.0));// between the two west corners
  CHECK(corners.height(5.0, 5.0) == Approx(1.5));// average of all four corners
}

TEST_CASE("HeightGrid: a planar ramp reproduces its exact height and constant gradient", "[height_grid]")
{
  const auto ramp = east_ramp();

  CHECK(ramp.height(7.0, 3.0) == Approx(0.7));
  CHECK(ramp.gradient(7.0, 3.0).east == Approx(0.1));
  CHECK(ramp.gradient(7.0, 3.0).north == Approx(0.0).margin(1e-12));
}

TEST_CASE("HeightGrid: the gradient matches finite differences of the height", "[height_grid]")
{
  constexpr double h = 1e-5;
  const auto grid = east_ramp();
  for (const auto [x, y] : { std::pair{ 6.0, 3.0 }, { 12.0, 7.0 }, { 3.0, 2.0 } }) {
    const auto gradient = grid.gradient(x, y);
    CHECK(gradient.east == Approx((grid.height(x + h, y) - grid.height(x - h, y)) / (2 * h)).margin(1e-7));
    CHECK(gradient.north == Approx((grid.height(x, y + h) - grid.height(x, y - h)) / (2 * h)).margin(1e-7));
  }
}

TEST_CASE("HeightGrid: clamps to the edge outside the covered area", "[height_grid]")
{
  const auto ramp = east_ramp();// covers x in [0, 20]

  CHECK(ramp.height(100.0, 3.0) == Approx(2.0));// the east edge height (0.1 * 20)
  CHECK(ramp.height(-50.0, 3.0) == Approx(0.0));// the west edge height
  CHECK(ramp.gradient(100.0, 3.0).east == Approx(0.0).margin(1e-12));// flat beyond the coverage
}

TEST_CASE("HeightGrid: past each edge, the gradient across the edge is zero and the one along it stays",
  "[height_grid]")
{
  // A plane that rises 0.1 to the east and 0.2 to the north, over x and y in [0, 20].
  control::HeightGrid plane{ .origin_x = 0.0, .origin_y = 0.0, .spacing = 5.0, .columns = 5, .rows = 5, .heights = {} };
  for (int r = 0; r < plane.rows; ++r) {
    for (int c = 0; c < plane.columns; ++c) { plane.heights.push_back(0.1 * c * plane.spacing + 0.2 * r * plane.spacing); }
  }

  for (const double x : { -30.0, -0.1, 20.1, 50.0 }) {
    CAPTURE(x);
    CHECK(plane.gradient(x, 7.0).east == Approx(0.0).margin(1e-12));
    CHECK(plane.gradient(x, 7.0).north == Approx(0.2));
  }
  for (const double y : { -30.0, -0.1, 20.1, 50.0 }) {
    CAPTURE(y);
    CHECK(plane.gradient(7.0, y).east == Approx(0.1));
    CHECK(plane.gradient(7.0, y).north == Approx(0.0).margin(1e-12));
  }
}

TEST_CASE("HeightGrid: the gradient on each edge is that of the cell next to it", "[height_grid]")
{
  CHECK(corners.gradient(0.0, 0.0).east == Approx(0.1));
  CHECK(corners.gradient(0.0, 0.0).north == Approx(0.2));
  CHECK(corners.gradient(10.0, 10.0).east == Approx(0.1));
  CHECK(corners.gradient(10.0, 10.0).north == Approx(0.2));
}

TEST_CASE("Terrain: a height-grid sample adds to the analytic height and gradient", "[terrain][height_grid]")
{
  // Grid contributes a north ramp dh/dy = 0.05; the analytic base adds an east grade of 0.1.
  control::HeightGrid north_ramp{ .origin_x = 0.0, .origin_y = 0.0, .spacing = 5.0, .columns = 3, .rows = 5, .heights = {} };
  for (int r = 0; r < north_ramp.rows; ++r) {
    for (int c = 0; c < north_ramp.columns; ++c) { north_ramp.heights.push_back(0.05 * (r * north_ramp.spacing)); }
  }
  const control::Terrain terrain{ .grade_east = 0.1,
    .samples = std::make_shared<const control::HeightGrid>(north_ramp) };

  CHECK(terrain.height(10.0, 8.0) == Approx(0.1 * 10.0 + 0.05 * 8.0));
  CHECK(terrain.gradient(10.0, 8.0).east == Approx(0.1));
  CHECK(terrain.gradient(10.0, 8.0).north == Approx(0.05));
}
