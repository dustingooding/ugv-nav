#include "costmap/footprint.hpp"

#include <algorithm>
#include <cmath>

#include "polygon.hpp"

namespace costmap {

auto Footprint::inscribed_radius() const -> double
{
  if (not contains({ .x = 0.0, .y = 0.0 })) { return 0.0; }
  return distance_to_boundary(outline, {});
}

auto Footprint::circumscribed_radius() const -> double
{
  double farthest = 0.0;
  for (const auto& vertex : outline) { farthest = std::max(farthest, std::hypot(vertex.x, vertex.y)); }
  return farthest;
}

auto Footprint::contains(Point point) const -> bool { return costmap::contains(outline, point); }

auto Footprint::turned() const -> Footprint
{
  auto footprint = *this;
  for (auto& corner : footprint.outline) { corner = { .x = -corner.x, .y = -corner.y }; }
  return footprint;
}

}// namespace costmap
