#pragma once

#include <functional>
#include <optional>
#include <vector>

#include "control/path.hpp"
#include "costmap/grid.hpp"
#include "costmap/tile_grid.hpp"

namespace planning {

// The area of the planner's map: a grid, and the part of it that the map holds (empty: all of it).
struct MapArea
{
  costmap::GridGeometry geometry;
  costmap::AreaFilter holds;
};

// A straight stretch that the vehicle drives, or a place where it is (both ends at one point).
struct Leg
{
  costmap::Point from;
  costmap::Point to;
};

struct MapAreaParams
{
  double margin{ 60.0 };// [m] a new area reaches this far past the legs
  double clearance{ 20.0 };// [m] the area is wide enough while it reaches this far past the legs
  double largest_box{ 1.0e6 };// [m²] a box of more than this becomes a strip along the legs

  auto operator==(const MapAreaParams&) const -> bool = default;
};

// The legs along a course, and the place of the vehicle: the smooth path that the vehicle drives, in short straight
// pieces, and the lines between the waypoints. The path can go far to the side of a long line, and the search of a way
// around goes from waypoint to waypoint.
auto legs_of(const control::Path& path, costmap::Point vehicle) -> std::vector<Leg>;

// The area for a map that has to cover `legs`, on the lattice of cells of `home`. Empty when the area is wide enough
// as it is: `covers` says whether the map holds a point.
// - It is the box around `now`, `home` and the legs with their margin.
// - When that box is larger than largest_box: the box around the legs alone.
// - When that box is too large too: a strip of the margin on each side of the legs.
auto wider_area(const MapArea& now,
  const std::function<bool(costmap::Point)>& covers,
  const costmap::GridGeometry& home,
  const std::vector<Leg>& legs,
  const MapAreaParams& params) -> std::optional<MapArea>;

}// namespace planning
