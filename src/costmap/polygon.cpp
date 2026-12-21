#include "polygon.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace costmap {

namespace {
  // Positive when `c` is to the left of the line from `a` to `b`.
  auto side_of(Point a, Point b, Point c) -> double { return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x); }

  auto opposite_sides(double first, double second) -> bool
  {
    return (first > 0.0 and second < 0.0) or (first < 0.0 and second > 0.0);
  }

  auto any_inside(std::span<const Point> points, std::span<const Point> polygon) -> bool
  {
    return std::ranges::any_of(points, [&](Point point) {
      return contains(polygon, point) and distance_to_boundary(polygon, point) > 0.0;
    });
  }
}// namespace

auto distance_to_segment(Point point, Point a, Point b) -> double
{
  const double dx = b.x - a.x;
  const double dy = b.y - a.y;
  const double length_squared = dx * dx + dy * dy;
  const double along =
    length_squared > 0.0 ? std::clamp(((point.x - a.x) * dx + (point.y - a.y) * dy) / length_squared, 0.0, 1.0) : 0.0;
  return std::hypot(point.x - (a.x + along * dx), point.y - (a.y + along * dy));
}

auto segments_cross(Point a, Point b, Point c, Point d) -> bool
{
  return opposite_sides(side_of(a, b, c), side_of(a, b, d)) and opposite_sides(side_of(c, d, a), side_of(c, d, b));
}

auto segments_meet(Point a, Point b, Point c, Point d) -> bool
{
  if (segments_cross(a, b, c, d)) { return true; }
  // Segments that meet without crossing touch at an end of one of them.
  constexpr double touching = 1e-9;// [m]
  return std::min({ distance_to_segment(a, c, d), distance_to_segment(b, c, d), distance_to_segment(c, a, b),
           distance_to_segment(d, a, b) })
         <= touching;
}

auto contains(std::span<const Point> polygon, Point point) -> bool
{
  // Even-odd rule: count the edges that a ray from `point` toward +x crosses.
  bool inside = false;
  for (std::size_t i = 0, j = polygon.size() - 1; i < polygon.size(); j = i++) {
    const auto& a = polygon[i];
    const auto& b = polygon[j];
    const bool spans = (a.y > point.y) != (b.y > point.y);
    if (spans and point.x < a.x + (point.y - a.y) * (b.x - a.x) / (b.y - a.y)) { inside = not inside; }
  }
  return inside;
}

auto distance_to_boundary(std::span<const Point> polygon, Point point) -> double
{
  double nearest = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < polygon.size(); ++i) {
    nearest = std::min(nearest, distance_to_segment(point, polygon[i], polygon[(i + 1) % polygon.size()]));
  }
  return nearest;
}

auto overlap(std::span<const Point> a, std::span<const Point> b) -> bool
{
  for (std::size_t i = 0; i < a.size(); ++i) {
    for (std::size_t j = 0; j < b.size(); ++j) {
      if (segments_cross(a[i], a[(i + 1) % a.size()], b[j], b[(j + 1) % b.size()])) { return true; }
    }
  }
  return any_inside(a, b) or any_inside(b, a);
}

auto distance_between(std::span<const Point> a, std::span<const Point> b) -> double
{
  double nearest = std::numeric_limits<double>::infinity();
  for (const auto& corner : a) { nearest = std::min(nearest, distance_to_boundary(b, corner)); }
  for (const auto& corner : b) { nearest = std::min(nearest, distance_to_boundary(a, corner)); }
  return nearest;
}

}// namespace costmap
