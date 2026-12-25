#pragma once

#include <memory>
#include <vector>

#include "costmap/grid.hpp"
#include "costmap/ground_map.hpp"

namespace costmap {

// What the planner knows of the ground in an area, from before this drive. It is a message: plain data that the planner
// sends to the control side.
// - prior: the ground that the planner's map states, row by row (see GridGeometry).
// - earlier_drives: what the vehicle learned on its earlier drives, row by row. Empty when it learned nothing.
// It has no reading of this drive. The control side holds those itself, so that no reading counts twice.
struct GroundSnapshot
{
  GridGeometry area;
  std::vector<GroundEstimate> prior;
  std::vector<GroundEstimate> earlier_drives;
};

// The snapshot of `area`, from the ground that `map` knows without its learned sources, and from `earlier_drives`, which
// can be empty.
auto snapshot_of(const GroundMap& map, const GroundSource& earlier_drives, const GridGeometry& area) -> GroundSnapshot;

// Sources for the ground map: the two parts of `snapshot`. They know nothing outside its area.
auto prior_source(std::shared_ptr<const GroundSnapshot> snapshot) -> GroundSource;
auto earlier_drives_source(std::shared_ptr<const GroundSnapshot> snapshot) -> GroundSource;

}// namespace costmap
