#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>

#include "costmap/costmap.hpp"

using Catch::Approx;
using costmap::Costmap;
using costmap::CostmapParams;
using costmap::Estimate;
using costmap::GridGeometry;
using costmap::Point;

namespace {
// 10 m by 10 m of 1 m cells, centered on the origin.
const GridGeometry window{ .origin_x = -5.0, .origin_y = -5.0, .resolution = 1.0, .columns = 10, .rows = 10 };
const CostmapParams params{ .unknown_cost = 64.0, .inflation_margin = 0.5, .cost_scaling_factor = 3.0 };
const costmap::Footprint square{ .outline = { { -0.5, -0.5 }, { 0.5, -0.5 }, { 0.5, 0.5 }, { -0.5, 0.5 } } };

// A cost that changes from cell to cell, with a lethal wall along x = 7.5.
auto ground(Point center) -> Estimate
{
  if (std::abs(center.x - 7.5) < 0.6) { return { .value = costmap::lethal, .confidence = 1.0 }; }
  return { .value = 10.0 + std::abs(center.y), .confidence = 1.0 };
}

auto counting(int& calls) -> costmap::CostLayer
{
  return [&calls](Point center) {
    ++calls;
    return ground(center);
  };
}
}// namespace

TEST_CASE("Rolling costmap: recentering moves the window by whole cells to the new center", "[costmap][rolling]")
{
  int calls = 0;
  Costmap rolling{ window, params, square };
  rolling.set_layer("ground", counting(calls));
  rolling.rebuild();

  CHECK(rolling.recenter({ .x = 3.2, .y = -1.9 }));

  CHECK(rolling.geometry().origin_x == Approx(-2.0));
  CHECK(rolling.geometry().origin_y == Approx(-7.0));
  CHECK(rolling.geometry().columns == 10);
  CHECK(rolling.geometry().rows == 10);
}

TEST_CASE("Rolling costmap: after a recenter the cells equal a map built at the new place", "[costmap][rolling]")
{
  int calls = 0;
  Costmap rolling{ window, params, square };
  rolling.set_layer("ground", counting(calls));
  rolling.rebuild();
  (void)rolling.recenter({ .x = 3.2, .y = -1.9 });

  Costmap fresh{ rolling.geometry(), params, square };
  fresh.set_layer("ground", ground);
  fresh.rebuild();
  for (int row = 0; row < 10; ++row) {
    for (int column = 0; column < 10; ++column) {
      const auto center = fresh.geometry().center({ .column = column, .row = row });
      CHECK(rolling.at(center.x, center.y)->value == Approx(fresh.at(center.x, center.y)->value));
    }
  }
}

TEST_CASE("Rolling costmap: a recenter samples the layers only in the new cells", "[costmap][rolling]")
{
  int calls = 0;
  Costmap rolling{ window, params, square };
  rolling.set_layer("ground", counting(calls));
  rolling.rebuild();
  calls = 0;

  (void)rolling.recenter({ .x = 3.2, .y = 0.0 });

  // Three new columns of ten cells.
  CHECK(calls == 30);
}

TEST_CASE("Rolling costmap: a move of less than half a cell leaves the window where it is", "[costmap][rolling]")
{
  int calls = 0;
  Costmap rolling{ window, params, square };
  rolling.set_layer("ground", counting(calls));
  rolling.rebuild();
  calls = 0;

  CHECK_FALSE(rolling.recenter({ .x = 0.4, .y = -0.3 }));

  CHECK(rolling.geometry() == window);
  CHECK(calls == 0);
}
