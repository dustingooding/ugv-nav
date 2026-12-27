#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "costmap/costmap.hpp"

using Catch::Approx;
using costmap::Costmap;
using costmap::CostmapParams;
using costmap::Estimate;
using costmap::GridGeometry;
using costmap::Point;

namespace {
// 10 m by 10 m of 1 m cells from the origin.
const GridGeometry ten_by_ten{ .origin_x = 0.0, .origin_y = 0.0, .resolution = 1.0, .columns = 10, .rows = 10 };

auto uniform(double cost, double confidence) -> costmap::CostLayer
{
  return [=](Point) { return Estimate{ .value = cost, .confidence = confidence }; };
}

auto params_with_unknown(double unknown_cost) -> CostmapParams
{
  return { .unknown_cost = unknown_cost, .inflation_margin = 0.0 };
}

auto built(Costmap costmap) -> Costmap
{
  costmap.rebuild();
  return costmap;
}
}// namespace

TEST_CASE("Costmap: with no layer every cell is unknown at the unknown cost", "[costmap][master]")
{
  const auto costmap = built(Costmap{ ten_by_ten, params_with_unknown(64.0) });
  CHECK(costmap.at(5.0, 5.0)->value == Approx(64.0));
  CHECK(costmap.at(5.0, 5.0)->confidence == 0.0);
  CHECK(costmap.nav2_value(5.0, 5.0) == costmap::no_information);
}

TEST_CASE("Costmap: a certain free layer makes the cells free", "[costmap][master]")
{
  Costmap costmap{ ten_by_ten, params_with_unknown(64.0) };
  costmap.set_layer("ground", uniform(0.0, 1.0));
  costmap.rebuild();
  CHECK(costmap.nav2_value(5.0, 5.0) == costmap::free_space);
}

TEST_CASE("Costmap: a cell has the cost that its layer gives, whatever the confidence", "[costmap][master]")
{
  for (const double confidence : { 0.05, 0.6, 1.0 }) {
    Costmap costmap{ ten_by_ten, params_with_unknown(64.0) };
    costmap.set_layer("ground", uniform(20.0, confidence));
    costmap.rebuild();
    CHECK(costmap.at(5.0, 5.0)->value == Approx(20.0));
    CHECK(costmap.at(5.0, 5.0)->confidence == Approx(confidence));
  }
}

TEST_CASE("Costmap: a certain lethal layer makes the cells lethal", "[costmap][master]")
{
  Costmap costmap{ ten_by_ten, params_with_unknown(64.0) };
  costmap.set_layer("ground", uniform(costmap::lethal, 1.0));
  costmap.rebuild();
  CHECK(costmap.nav2_value(5.0, 5.0) == costmap::lethal);
}

TEST_CASE("Costmap: a lethal layer of low confidence is very expensive, not lethal", "[costmap][master]")
{
  Costmap costmap{ ten_by_ten, params_with_unknown(64.0) };
  costmap.set_layer("ground", uniform(costmap::lethal, 0.6));
  costmap.rebuild();
  CHECK(costmap.nav2_value(5.0, 5.0) == costmap::max_graded);
}

TEST_CASE("Costmap: a lethal layer at the lethal confidence makes the cells lethal", "[costmap][master]")
{
  Costmap costmap{ ten_by_ten, params_with_unknown(64.0) };
  costmap.set_layer("ground", uniform(costmap::lethal, 0.9));
  costmap.rebuild();
  CHECK(costmap.nav2_value(5.0, 5.0) == costmap::lethal);
}

TEST_CASE("Costmap: a lethal layer just below the lethal confidence is very expensive, not lethal", "[costmap][master]")
{
  Costmap costmap{ ten_by_ten, { .unknown_cost = 64.0, .inflation_margin = 0.0, .lethal_confidence = 0.95 } };
  costmap.set_layer("ground", uniform(costmap::lethal, 0.9));
  costmap.rebuild();
  CHECK(costmap.nav2_value(5.0, 5.0) <= costmap::max_graded);
}

TEST_CASE("Costmap: a free layer of more confidence overrules a lethal layer at the lethal confidence",
  "[costmap][master]")
{
  Costmap costmap{ ten_by_ten, params_with_unknown(64.0) };
  costmap.set_layer("ground", uniform(costmap::lethal, 0.9));
  costmap.set_layer("sensed", uniform(0.0, 1.0));
  costmap.rebuild();
  CHECK(costmap.nav2_value(5.0, 5.0) <= costmap::max_graded);
}

TEST_CASE("Costmap: layers fuse by confidence, so a certain layer overrules a moderate one", "[costmap][master]")
{
  Costmap costmap{ ten_by_ten, params_with_unknown(64.0) };
  costmap.set_layer("ground", uniform(0.0, 0.6));
  costmap.set_layer("keep_out", uniform(costmap::lethal, 1.0));
  costmap.rebuild();
  CHECK(costmap.nav2_value(5.0, 5.0) == costmap::lethal);
}

TEST_CASE("Costmap: a layer of no confidence at a cell leaves the other layers", "[costmap][master]")
{
  Costmap costmap{ ten_by_ten, params_with_unknown(64.0) };
  costmap.set_layer("ground", uniform(0.0, 1.0));
  costmap.set_layer("keep_out", uniform(costmap::lethal, 0.0));
  costmap.rebuild();
  CHECK(costmap.nav2_value(5.0, 5.0) == costmap::free_space);
}

TEST_CASE("Costmap: a point outside the grid has no cost", "[costmap][master]")
{
  const auto costmap = built(Costmap{ ten_by_ten, params_with_unknown(64.0) });
  CHECK_FALSE(costmap.at(-1.0, 5.0).has_value());
  CHECK(costmap.nav2_value(-1.0, 5.0) == costmap::no_information);
}

TEST_CASE("Costmap: a window rebuild changes only the cells in the window", "[costmap][master]")
{
  Costmap costmap{ ten_by_ten, params_with_unknown(64.0) };
  costmap.set_layer("ground", uniform(0.0, 1.0));
  costmap.rebuild();
  costmap.set_layer("ground", uniform(100.0, 1.0));
  costmap.rebuild({ .x = 0.0, .y = 0.0 }, { .x = 2.5, .y = 2.5 });
  CHECK(costmap.nav2_value(1.5, 1.5) == 100);
  CHECK(costmap.nav2_value(7.5, 7.5) == costmap::free_space);
}

TEST_CASE("Costmap: exports nav2 values row by row", "[costmap][master]")
{
  Costmap costmap{ ten_by_ten, params_with_unknown(64.0) };
  costmap.set_layer("ground", [](Point center) {
    return Estimate{ .value = center.x < 1.0 ? 0.0 : 100.0, .confidence = 1.0 };
  });
  costmap.rebuild();
  const auto values = costmap.nav2_values();
  REQUIRE(values.size() == 100);
  CHECK(values[0] == costmap::free_space);
  CHECK(values[1] == 100);
  CHECK(values[10] == costmap::free_space);
}

TEST_CASE("Costmap: a certain lethal layer overrules a certain free layer", "[costmap][master]")
{
  Costmap costmap{ ten_by_ten, params_with_unknown(64.0) };
  costmap.set_layer("ground", uniform(0.0, 1.0));
  costmap.set_layer("keep_out", uniform(costmap::lethal, 1.0));
  costmap.rebuild();
  CHECK(costmap.nav2_value(5.0, 5.0) == costmap::lethal);
}

TEST_CASE("Costmap: a cost floor raises the cells below it, whatever the confidence of their layers",
  "[costmap][floor]")
{
  Costmap costmap{ ten_by_ten, params_with_unknown(64.0) };
  costmap.set_layer("ground", uniform(0.0, 1.0));
  costmap.set_floor("zones", [](Point center) { return center.x < 5.0 ? costmap::lethal : costmap::free_space; });
  costmap.rebuild();
  CHECK(costmap.nav2_value(2.0, 5.0) == costmap::lethal);
  CHECK(costmap.nav2_value(8.0, 5.0) == costmap::free_space);
}

TEST_CASE("Costmap: a cost floor does not lower a lethal cell", "[costmap][floor]")
{
  Costmap costmap{ ten_by_ten, params_with_unknown(64.0) };
  costmap.set_layer("ground", uniform(costmap::lethal, 1.0));
  costmap.set_floor("zones", [](Point) { return costmap::inscribed; });
  costmap.rebuild();
  CHECK(costmap.nav2_value(5.0, 5.0) == costmap::lethal);
}

TEST_CASE("Costmap: a cell keeps its layers when its cost floor is removed", "[costmap][floor]")
{
  Costmap costmap{ ten_by_ten, params_with_unknown(64.0) };
  costmap.set_layer("ground", uniform(0.0, 1.0));
  costmap.set_floor("zones", [](Point) { return costmap::lethal; });
  costmap.rebuild();
  costmap.remove_floor("zones");
  costmap.rebuild();
  CHECK(costmap.nav2_value(5.0, 5.0) == costmap::free_space);
}
