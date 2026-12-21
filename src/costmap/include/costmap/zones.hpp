#pragma once

#include <optional>
#include <span>
#include <string>
#include <vector>

#include "costmap/costmap.hpp"
#include "costmap/footprint.hpp"
#include "costmap/grid.hpp"

namespace costmap {

// keep_out: the vehicle outline stays outside the zone. keep_in: the outline stays inside the union of the keep-in
// zones. A keep-out zone inside a keep-in zone wins.
enum class ZoneKind { keep_out, keep_in };

// A zone that the operator declares: a simple polygon in `map`, in order around it.
struct Zone
{
  std::string name;
  ZoneKind kind{ ZoneKind::keep_out };
  std::vector<Point> boundary;

  auto operator==(const Zone&) const -> bool = default;
};

// Whether `boundary` is a simple polygon: at least three corners, an area, and no edges that cross or touch.
auto is_simple_polygon(std::span<const Point> boundary) -> bool;

// [m] How far `point` is inside the allowed ground: the distance to the nearest zone edge that matters, negative on
// ground that is not allowed. Infinite with no zones. Where keep-in zones overlap, it is the distance to the edge of
// one of them, which can be less than the distance to the edge of their union. Thus keep-in zones that the vehicle
// drives between must overlap, by more than the vehicle and its margins.
auto clearance(std::span<const Zone> zones, Point point) -> double;

// The kind of a zone that the footprint at `pose` breaks: it comes closer than `margin` [m] to a keep-out zone, or to
// the edge of the keep-in zones from inside. With no margin, the outline may touch a zone edge. Empty when the footprint
// keeps clear of all zones.
auto broken_zone(std::span<const Zone> zones, const Footprint& footprint, const Pose& pose, double margin = 0.0)
  -> std::optional<ZoneKind>;

// The place on a path where the footprint first breaks a zone.
struct ZoneEntry
{
  std::size_t pose{};// index among the poses
  double distance{};// [m] along the poses
  ZoneKind kind{};
};

// How a path meets the zones.
// - A path that starts clear of the zones by the margin may not come closer to them.
// - A path that starts in a zone may leave it, but not come back. A path that starts within the margin of a zone may
//   leave the margin, but not enter the zone.
struct ZonePathCheck
{
  std::size_t clear_from{};// index of the first pose clear of the zones by the margin: 0 unless the path starts in them
  std::optional<ZoneEntry> entry;// where the path breaks this rule. At its start when it never gets clear.
};
auto check_path(std::span<const Zone> zones, const Footprint& footprint, std::span<const Pose> poses, double margin)
  -> ZonePathCheck;

}// namespace costmap
