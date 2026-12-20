#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>

#include "costmap/costmap.hpp"

using Catch::Approx;
using costmap::Costmap;
using costmap::CostmapParams;
using costmap::Estimate;
using costmap::Footprint;
using costmap::GridGeometry;
using costmap::Point;

namespace {
// 20 m by 20 m of 0.5 m cells from the origin.
const GridGeometry twenty_by_twenty{ .origin_x = 0.0, .origin_y = 0.0, .resolution = 0.5, .columns = 40, .rows = 40 };

// A square body 2 m on a side about base_link: inscribed radius 1 m, circumscribed radius √2 m.
const Footprint square_body{ .outline = { { .x = -1.0, .y = -1.0 },
                               { .x = 1.0, .y = -1.0 },
                               { .x = 1.0, .y = 1.0 },
                               { .x = -1.0, .y = 1.0 } } };

const CostmapParams one_meter_margin{ .unknown_cost = 64.0, .inflation_margin = 1.0, .cost_scaling_factor = 3.0 };

// Free ground with one lethal cell, the cell around (10.25, 10.25), at `confidence`.
auto one_lethal_cell(double confidence) -> costmap::CostLayer
{
  return [=](Point center) {
    const bool is_lethal_cell = std::abs(center.x - 10.25) < 0.1 and std::abs(center.y - 10.25) < 0.1;
    return is_lethal_cell ? Estimate{ .value = costmap::lethal, .confidence = confidence }
                          : Estimate{ .value = 0.0, .confidence = 1.0 };
  };
}

auto inflated_around_one_lethal_cell(double confidence) -> Costmap
{
  Costmap costmap{ twenty_by_twenty, one_meter_margin, square_body };
  costmap.set_layer("ground", one_lethal_cell(confidence));
  costmap.rebuild();
  return costmap;
}
}// namespace

TEST_CASE("Inflation: reaches the circumscribed radius plus the margin", "[costmap][inflation]")
{
  const Costmap costmap{ twenty_by_twenty, one_meter_margin, square_body };
  CHECK(costmap.inflation_radius() == Approx(std::sqrt(2.0) + 1.0));
}

TEST_CASE("Inflation: a lethal cell stays lethal", "[costmap][inflation]")
{
  CHECK(inflated_around_one_lethal_cell(1.0).nav2_value(10.25, 10.25) == costmap::lethal);
}

TEST_CASE("Inflation: cells within the inscribed radius of a lethal cell are inscribed", "[costmap][inflation]")
{
  const auto costmap = inflated_around_one_lethal_cell(1.0);
  CHECK(costmap.nav2_value(11.25, 10.25) == costmap::inscribed);
  CHECK(costmap.nav2_value(10.25, 9.25) == costmap::inscribed);
}

TEST_CASE("Inflation: the cost falls with distance past the inscribed radius", "[costmap][inflation]")
{
  const auto costmap = inflated_around_one_lethal_cell(1.0);
  const auto near = costmap.nav2_value(11.75, 10.25);
  const auto far = costmap.nav2_value(12.25, 10.25);
  CHECK(near < costmap::inscribed);
  CHECK(far < near);
  CHECK(far > costmap::free_space);
}

TEST_CASE("Inflation: cells past the inflation radius keep their own cost", "[costmap][inflation]")
{
  CHECK(inflated_around_one_lethal_cell(1.0).nav2_value(13.25, 10.25) == costmap::free_space);
}

TEST_CASE("Inflation: a lethal cost of low confidence does not inflate", "[costmap][inflation]")
{
  CHECK(inflated_around_one_lethal_cell(0.6).nav2_value(11.25, 10.25) == costmap::free_space);
}

TEST_CASE("Inflation: a window rebuild that clears a lethal cell clears its inflation", "[costmap][inflation]")
{
  auto costmap = inflated_around_one_lethal_cell(1.0);
  costmap.set_layer("ground", [](Point) { return Estimate{ .value = 0.0, .confidence = 1.0 }; });
  costmap.rebuild({ .x = 10.0, .y = 10.0 }, { .x = 10.4, .y = 10.4 });
  CHECK(costmap.nav2_value(11.25, 10.25) == costmap::free_space);
  CHECK(costmap.nav2_value(12.25, 10.25) == costmap::free_space);
}

TEST_CASE("Inflation: a window rebuild that adds a lethal cell inflates around it", "[costmap][inflation]")
{
  Costmap costmap{ twenty_by_twenty, one_meter_margin, square_body };
  costmap.set_layer("ground", [](Point) { return Estimate{ .value = 0.0, .confidence = 1.0 }; });
  costmap.rebuild();
  costmap.set_layer("ground", one_lethal_cell(1.0));
  costmap.rebuild({ .x = 10.0, .y = 10.0 }, { .x = 10.4, .y = 10.4 });
  CHECK(costmap.nav2_value(11.25, 10.25) == costmap::inscribed);
  CHECK(costmap.nav2_value(12.25, 10.25) > costmap::free_space);
}
