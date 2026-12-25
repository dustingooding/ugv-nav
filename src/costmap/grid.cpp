#include "costmap/grid.hpp"

#include <algorithm>
#include <cmath>

namespace costmap {

namespace {
  // The index along one axis of the cell that holds `offset` from the origin. Not clipped to the grid.
  auto unclipped_index(double offset, double resolution) -> int
  {
    return static_cast<int>(std::floor(offset / resolution));
  }
}// namespace

auto GridGeometry::covering(Point lower_left, Point upper_right, double resolution) -> GridGeometry
{
  const auto cells_over = [resolution](double length) {
    return std::max(1, static_cast<int>(std::ceil(length / resolution - 1e-9)));
  };
  return { .origin_x = lower_left.x,
    .origin_y = lower_left.y,
    .resolution = resolution,
    .columns = cells_over(upper_right.x - lower_left.x),
    .rows = cells_over(upper_right.y - lower_left.y) };
}

auto GridGeometry::around(Point place, double size, double resolution) -> GridGeometry
{
  const auto corner = [&](double middle) { return std::floor((middle - 0.5 * size) / resolution) * resolution; };
  const Point lower_left{ .x = corner(place.x), .y = corner(place.y) };
  return covering(lower_left, { .x = lower_left.x + size, .y = lower_left.y + size }, resolution);
}

auto GridGeometry::recentered(Point center) const -> GridGeometry
{
  const auto shift = [&](double to, double origin, int cells) {
    const double middle = origin + 0.5 * resolution * cells;
    return static_cast<double>(std::lround((to - middle) / resolution)) * resolution;
  };
  auto moved = *this;
  moved.origin_x += shift(center.x, origin_x, columns);
  moved.origin_y += shift(center.y, origin_y, rows);
  return moved;
}

auto GridGeometry::widened(double range) const -> GridGeometry
{
  const int reach = static_cast<int>(std::ceil(range / resolution));
  auto wide = *this;
  wide.origin_x -= reach * resolution;
  wide.origin_y -= reach * resolution;
  wide.columns += 2 * reach;
  wide.rows += 2 * reach;
  return wide;
}

auto GridGeometry::cell_at(double x, double y) const -> std::optional<Cell>
{
  const Cell cell{ .column = unclipped_index(x - origin_x, resolution), .row = unclipped_index(y - origin_y, resolution) };
  return contains(cell) ? std::optional{ cell } : std::nullopt;
}

auto GridGeometry::contains(Cell cell) const -> bool
{
  return cell.column >= 0 and cell.column < columns and cell.row >= 0 and cell.row < rows;
}

auto GridGeometry::center(Cell cell) const -> Point
{
  return { .x = origin_x + (cell.column + 0.5) * resolution, .y = origin_y + (cell.row + 0.5) * resolution };
}

auto GridGeometry::index(Cell cell) const -> std::size_t
{
  return static_cast<std::size_t>(cell.row) * static_cast<std::size_t>(columns) + static_cast<std::size_t>(cell.column);
}

auto GridGeometry::cell_count() const -> std::size_t
{
  return static_cast<std::size_t>(columns) * static_cast<std::size_t>(rows);
}

auto GridGeometry::cells_touching(Point lower_left, Point upper_right) const -> CellWindow
{
  return { .first = { .column = std::max(0, unclipped_index(lower_left.x - origin_x, resolution)),
             .row = std::max(0, unclipped_index(lower_left.y - origin_y, resolution)) },
    .last = { .column = std::min(columns - 1, unclipped_index(upper_right.x - origin_x, resolution)),
      .row = std::min(rows - 1, unclipped_index(upper_right.y - origin_y, resolution)) } };
}

auto GridGeometry::all_cells() const -> CellWindow
{
  return { .first = { .column = 0, .row = 0 }, .last = { .column = columns - 1, .row = rows - 1 } };
}

}// namespace costmap
