#include "costmap/footprint.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace costmap {

namespace {
  // Distance from `point` to the segment from `a` to `b`.
  auto distance_to_segment(Point point, Point a, Point b) -> double
  {
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    const double length_squared = dx * dx + dy * dy;
    const double along =
      length_squared > 0.0 ? std::clamp(((point.x - a.x) * dx + (point.y - a.y) * dy) / length_squared, 0.0, 1.0) : 0.0;
    return std::hypot(point.x - (a.x + along * dx), point.y - (a.y + along * dy));
  }
}// namespace

auto Footprint::inscribed_radius() const -> double
{
  if (not contains({ .x = 0.0, .y = 0.0 })) { return 0.0; }
  double nearest = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < outline.size(); ++i) {
    nearest = std::min(nearest, distance_to_segment({}, outline[i], outline[(i + 1) % outline.size()]));
  }
  return nearest;
}

auto Footprint::circumscribed_radius() const -> double
{
  double farthest = 0.0;
  for (const auto& vertex : outline) { farthest = std::max(farthest, std::hypot(vertex.x, vertex.y)); }
  return farthest;
}

auto Footprint::contains(Point point) const -> bool
{
  // Even-odd rule: count the edges that a ray from `point` toward +x crosses.
  bool inside = false;
  for (std::size_t i = 0, j = outline.size() - 1; i < outline.size(); j = i++) {
    const auto& a = outline[i];
    const auto& b = outline[j];
    const bool spans = (a.y > point.y) != (b.y > point.y);
    if (spans and point.x < a.x + (point.y - a.y) * (b.x - a.x) / (b.y - a.y)) { inside = not inside; }
  }
  return inside;
}

}// namespace costmap
