#include "costmap/ground_snapshot.hpp"

#include <utility>

namespace costmap {

namespace {
  // Calls `ground_at` with the center of each cell, row by row.
  template<typename GroundAt> auto cells_of(const GridGeometry& area, GroundAt ground_at) -> std::vector<GroundEstimate>
  {
    std::vector<GroundEstimate> cells;
    cells.reserve(area.cell_count());
    for (int row = 0; row < area.rows; ++row) {
      for (int column = 0; column < area.columns; ++column) {
        const auto center = area.center({ .column = column, .row = row });
        cells.push_back(ground_at(center));
      }
    }
    return cells;
  }

  auto source_of(std::shared_ptr<const GroundSnapshot> snapshot, std::vector<GroundEstimate> GroundSnapshot::* part)
    -> GroundSource
  {
    return [snapshot = std::move(snapshot), part](double x, double y) -> GroundSample {
      const auto& cells = (*snapshot).*part;
      const auto cell = snapshot->area.cell_at(x, y);
      if (not cell or cells.empty()) { return {}; }
      return known_of(cells[snapshot->area.index(*cell)]);
    };
  }
}// namespace

auto snapshot_of(const GroundMap& map, const GroundSource& earlier_drives, const GridGeometry& area) -> GroundSnapshot
{
  GroundSnapshot snapshot{ .area = area,
    .prior = cells_of(area, [&](Point center) { return map.without_learned(center.x, center.y); }),
    .earlier_drives = {} };
  if (earlier_drives) {
    GroundMap learned;
    learned.set_source("earlier drives", earlier_drives);
    snapshot.earlier_drives = cells_of(area, [&](Point center) { return learned.at(center.x, center.y); });
  }
  return snapshot;
}

auto prior_source(std::shared_ptr<const GroundSnapshot> snapshot) -> GroundSource
{
  return source_of(std::move(snapshot), &GroundSnapshot::prior);
}

auto earlier_drives_source(std::shared_ptr<const GroundSnapshot> snapshot) -> GroundSource
{
  return source_of(std::move(snapshot), &GroundSnapshot::earlier_drives);
}

}// namespace costmap
