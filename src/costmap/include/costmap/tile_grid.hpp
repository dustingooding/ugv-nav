#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

#include "costmap/grid.hpp"

namespace costmap {

// Whether a grid holds the cells in the area from `lower_left` to `upper_right`. Empty: it holds all cells.
using AreaFilter = std::function<bool(Point lower_left, Point upper_right)>;

// One value for each cell of a grid, in square tiles. The grid holds only the tiles that its filter accepts, so a strip
// along a long route needs memory for the strip and not for the box around it.
template<typename Value> class TileGrid
{
public:
  static constexpr int tile_side = 64;// [cells]

  TileGrid(const GridGeometry& geometry, const Value& fill, const AreaFilter& holds = {})
    : tile_columns_{ tiles_over(geometry.columns) }
  {
    const int tile_rows = tiles_over(geometry.rows);
    slots_.assign(static_cast<std::size_t>(tile_columns_) * static_cast<std::size_t>(tile_rows), absent);
    for (int row = 0; row < tile_rows; ++row) {
      for (int column = 0; column < tile_columns_; ++column) {
        const CellWindow window{ .first = { .column = column * tile_side, .row = row * tile_side },
          .last = { .column = std::min(geometry.columns, (column + 1) * tile_side) - 1,
            .row = std::min(geometry.rows, (row + 1) * tile_side) - 1 } };
        if (holds and not holds(corner(geometry, window.first, 0), corner(geometry, window.last, 1))) { continue; }
        slots_[slot_index({ .column = column, .row = row })] = static_cast<std::int32_t>(tiles_.size());
        tiles_.push_back(window);
      }
    }
    values_.assign(tiles_.size() * tile_cells, fill);
  }

  // The cells below are cells of the grid.
  [[nodiscard]] auto holds(Cell cell) const -> bool { return slot_of(cell) != absent; }
  // The value of a cell that the grid holds.
  [[nodiscard]] auto operator[](Cell cell) const -> const Value& { return values_[value_index(cell)]; }
  [[nodiscard]] auto operator[](Cell cell) -> Value& { return values_[value_index(cell)]; }

  // The cells of each tile that the grid holds.
  [[nodiscard]] auto tiles() const -> const std::vector<CellWindow>& { return tiles_; }
  // The parts of `window` that the grid holds.
  [[nodiscard]] auto parts_of(CellWindow window) const -> std::vector<CellWindow>
  {
    std::vector<CellWindow> parts;
    if (window.empty()) { return parts; }
    for (int row = window.first.row / tile_side; row <= window.last.row / tile_side; ++row) {
      for (int column = window.first.column / tile_side; column <= window.last.column / tile_side; ++column) {
        const auto slot = slots_[slot_index({ .column = column, .row = row })];
        if (slot == absent) { continue; }
        const auto& tile = tiles_[static_cast<std::size_t>(slot)];
        parts.push_back({ .first = { .column = std::max(window.first.column, tile.first.column),
                            .row = std::max(window.first.row, tile.first.row) },
          .last = { .column = std::min(window.last.column, tile.last.column),
            .row = std::min(window.last.row, tile.last.row) } });
      }
    }
    return parts;
  }

private:
  static constexpr std::int32_t absent = -1;
  static constexpr std::size_t tile_cells = static_cast<std::size_t>(tile_side) * tile_side;

  static auto tiles_over(int cells) -> int { return (cells + tile_side - 1) / tile_side; }
  static auto corner(const GridGeometry& geometry, Cell cell, int past) -> Point
  {
    return { .x = geometry.origin_x + (cell.column + past) * geometry.resolution,
      .y = geometry.origin_y + (cell.row + past) * geometry.resolution };
  }
  [[nodiscard]] auto slot_index(Cell tile) const -> std::size_t
  {
    return static_cast<std::size_t>(tile.row) * static_cast<std::size_t>(tile_columns_)
           + static_cast<std::size_t>(tile.column);
  }
  [[nodiscard]] auto slot_of(Cell cell) const -> std::int32_t
  {
    return slots_[slot_index({ .column = cell.column / tile_side, .row = cell.row / tile_side })];
  }
  [[nodiscard]] auto value_index(Cell cell) const -> std::size_t
  {
    return static_cast<std::size_t>(slot_of(cell)) * tile_cells
           + static_cast<std::size_t>(cell.row % tile_side) * tile_side
           + static_cast<std::size_t>(cell.column % tile_side);
  }

  int tile_columns_;
  std::vector<std::int32_t> slots_;// the place of each tile in `tiles_`
  std::vector<CellWindow> tiles_;
  std::vector<Value> values_;
};

}// namespace costmap
