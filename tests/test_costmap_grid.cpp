#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "costmap/grid.hpp"

using Catch::Approx;
using costmap::Cell;
using costmap::GridGeometry;

namespace {
// 4 columns by 3 rows of 0.5 m cells, with the lower-left corner at (10, 20) in `map`.
const GridGeometry geometry{ .origin_x = 10.0, .origin_y = 20.0, .resolution = 0.5, .columns = 4, .rows = 3 };
}// namespace

TEST_CASE("GridGeometry: finds the cell that holds a point", "[costmap][grid]")
{
  const auto cell = geometry.cell_at(11.3, 20.9);
  REQUIRE(cell.has_value());
  CHECK(cell->column == 2);
  CHECK(cell->row == 1);
}

TEST_CASE("GridGeometry: a point outside the grid has no cell", "[costmap][grid]")
{
  CHECK_FALSE(geometry.cell_at(9.99, 20.5).has_value());
  CHECK_FALSE(geometry.cell_at(12.0, 20.5).has_value());
  CHECK_FALSE(geometry.cell_at(10.5, 21.5).has_value());
}

TEST_CASE("GridGeometry: gives the center of a cell in map", "[costmap][grid]")
{
  const auto center = geometry.center(Cell{ .column = 3, .row = 2 });
  CHECK(center.x == Approx(11.75));
  CHECK(center.y == Approx(21.25));
}

TEST_CASE("GridGeometry: indexes cells row by row", "[costmap][grid]")
{
  CHECK(geometry.cell_count() == 12);
  CHECK(geometry.index(Cell{ .column = 0, .row = 0 }) == 0);
  CHECK(geometry.index(Cell{ .column = 3, .row = 0 }) == 3);
  CHECK(geometry.index(Cell{ .column = 1, .row = 2 }) == 9);
}

TEST_CASE("GridGeometry: covers an area with whole cells", "[costmap][grid]")
{
  const auto covering = GridGeometry::covering({ .x = -1.0, .y = 2.0 }, { .x = 3.2, .y = 3.0 }, 0.5);
  CHECK(covering.origin_x == Approx(-1.0));
  CHECK(covering.origin_y == Approx(2.0));
  CHECK(covering.columns == 9);
  CHECK(covering.rows == 2);
}

TEST_CASE("GridGeometry: clips a window to the cells that it touches", "[costmap][grid]")
{
  const auto window = geometry.cells_touching({ .x = 10.6, .y = 19.0 }, { .x = 11.1, .y = 20.7 });
  CHECK(window.first.column == 1);
  CHECK(window.first.row == 0);
  CHECK(window.last.column == 2);
  CHECK(window.last.row == 1);
}

TEST_CASE("GridGeometry: a window outside the grid touches no cell", "[costmap][grid]")
{
  CHECK(geometry.cells_touching({ .x = 0.0, .y = 0.0 }, { .x = 1.0, .y = 1.0 }).empty());
}
