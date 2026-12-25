#pragma once

#include <cstddef>
#include <optional>

namespace costmap {

// A position in the `map` frame [m]: x east, y north.
struct Point
{
  double x{};
  double y{};

  auto operator==(const Point&) const -> bool = default;
};

struct Cell
{
  int column{};
  int row{};

  auto operator==(const Cell&) const -> bool = default;
};

// The cells from `first` to `last`, both included. It is empty when `last` is before `first` on either axis.
struct CellWindow
{
  Cell first;
  Cell last;

  [[nodiscard]] auto empty() const -> bool { return last.column < first.column or last.row < first.row; }
  [[nodiscard]] auto cell_count() const -> std::size_t
  {
    if (empty()) { return 0; }
    const auto columns = static_cast<std::size_t>(last.column - first.column + 1);
    return columns * static_cast<std::size_t>(last.row - first.row + 1);
  }
};

// Square cells of `resolution` [m] over the `map` frame. Cell (column, row) covers
// [origin_x + column · resolution, origin_x + (column + 1) · resolution) on x, and the same on y. Cells are stored row
// by row.
struct GridGeometry
{
  double origin_x{};
  double origin_y{};
  double resolution{ 0.5 };
  int columns{};
  int rows{};

  // The smallest grid of whole cells from `lower_left` that covers the area up to `upper_right`.
  static auto covering(Point lower_left, Point upper_right, double resolution) -> GridGeometry;

  // The cells of this grid and the cells around it, out to `range` [m] on each side.
  [[nodiscard]] auto widened(double range) const -> GridGeometry;

  [[nodiscard]] auto cell_at(double x, double y) const -> std::optional<Cell>;
  [[nodiscard]] auto contains(Cell cell) const -> bool;
  [[nodiscard]] auto center(Cell cell) const -> Point;
  [[nodiscard]] auto index(Cell cell) const -> std::size_t;
  [[nodiscard]] auto cell_count() const -> std::size_t;
  // The cells that the area from `lower_left` to `upper_right` touches, clipped to the grid.
  [[nodiscard]] auto cells_touching(Point lower_left, Point upper_right) const -> CellWindow;
  [[nodiscard]] auto all_cells() const -> CellWindow;

  auto operator==(const GridGeometry&) const -> bool = default;
};

}// namespace costmap
