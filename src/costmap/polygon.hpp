#pragma once

#include <span>

#include "costmap/grid.hpp"

// Plane geometry of simple polygons, given by their corners in order.
namespace costmap {

auto distance_to_segment(Point point, Point a, Point b) -> double;
// Whether the segments a-b and c-d have a point in common.
auto segments_meet(Point a, Point b, Point c, Point d) -> bool;
// Whether the segments a-b and c-d cross at a point inside both.
auto segments_cross(Point a, Point b, Point c, Point d) -> bool;
auto contains(std::span<const Point> polygon, Point point) -> bool;
// The distance from `point` to the nearest edge, inside or outside the polygon.
auto distance_to_boundary(std::span<const Point> polygon, Point point) -> double;
// Whether two polygons have area in common. An edge that only touches the other polygon is no overlap.
auto overlap(std::span<const Point> a, std::span<const Point> b) -> bool;
// The distance between the boundaries of two polygons that do not overlap.
auto distance_between(std::span<const Point> a, std::span<const Point> b) -> double;

}// namespace costmap
