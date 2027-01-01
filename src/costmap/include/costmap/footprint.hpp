#pragma once

#include <vector>

#include "costmap/grid.hpp"

namespace costmap {

// The vehicle's outline on the ground: a simple polygon in `base_link` (x forward, y left) [m], in order around it.
// An empty outline is a point at base_link.
struct Footprint
{
  std::vector<Point> outline;

  // [m] The radius of the largest circle about base_link inside the outline. Zero when base_link is outside it.
  [[nodiscard]] auto inscribed_radius() const -> double;
  // [m] The radius of the smallest circle about base_link that holds the outline.
  [[nodiscard]] auto circumscribed_radius() const -> double;
  // Whether `point` in base_link is inside the outline.
  [[nodiscard]] auto contains(Point point) const -> bool;
  // The same outline in base_link turned by 180°: the outline of a vehicle that backs up, on its direction of travel.
  // The two radii are the same.
  [[nodiscard]] auto turned() const -> Footprint;

  auto operator==(const Footprint&) const -> bool = default;
};

}// namespace costmap
