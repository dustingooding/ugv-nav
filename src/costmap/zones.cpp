#include "costmap/zones.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "polygon.hpp"

namespace costmap {

namespace {
  // [m] The spacing of the outline points that the keep-in check samples.
  constexpr double outline_step = 0.1;

  // Positive inside the polygon, negative outside it.
  auto depth_inside(std::span<const Point> polygon, Point point) -> double
  {
    const double distance = distance_to_boundary(polygon, point);
    return contains(polygon, point) ? distance : -distance;
  }

  auto keep_out_clearance(std::span<const Zone> zones, Point point) -> double
  {
    double nearest = std::numeric_limits<double>::infinity();
    for (const auto& zone : zones) {
      if (zone.kind == ZoneKind::keep_out) { nearest = std::min(nearest, -depth_inside(zone.boundary, point)); }
    }
    return nearest;
  }

  auto keep_in_clearance(std::span<const Zone> zones, Point point) -> double
  {
    double deepest = -std::numeric_limits<double>::infinity();
    bool any = false;
    for (const auto& zone : zones) {
      if (zone.kind != ZoneKind::keep_in) { continue; }
      any = true;
      deepest = std::max(deepest, depth_inside(zone.boundary, point));
    }
    return any ? deepest : std::numeric_limits<double>::infinity();
  }

  auto outline_at(const Footprint& footprint, const Pose& pose) -> std::vector<Point>
  {
    const double cos_yaw = std::cos(pose.yaw);
    const double sin_yaw = std::sin(pose.yaw);
    std::vector<Point> outline;
    for (const auto& corner : footprint.outline) {
      outline.push_back({ .x = pose.x + cos_yaw * corner.x - sin_yaw * corner.y,
        .y = pose.y + sin_yaw * corner.x + cos_yaw * corner.y });
    }
    if (outline.empty()) { outline.push_back({ .x = pose.x, .y = pose.y }); }
    return outline;
  }

  auto breaks_keep_out(std::span<const Zone> zones, std::span<const Point> outline, double margin) -> bool
  {
    return std::ranges::any_of(zones, [&](const Zone& zone) {
      if (zone.kind != ZoneKind::keep_out) { return false; }
      return overlap(outline, zone.boundary) or distance_between(outline, zone.boundary) < margin;
    });
  }

  auto breaks_keep_in(std::span<const Zone> zones, std::span<const Point> outline, double margin) -> bool
  {
    const auto too_near = [&](Point point) { return keep_in_clearance(zones, point) < margin; };
    for (std::size_t i = 0; i < outline.size(); ++i) {
      const auto& from = outline[i];
      const auto& to = outline[(i + 1) % outline.size()];
      const int steps = std::max(1, static_cast<int>(std::ceil(std::hypot(to.x - from.x, to.y - from.y) / outline_step)));
      for (int step = 0; step < steps; ++step) {
        const double along = static_cast<double>(step) / steps;
        if (too_near({ .x = from.x + along * (to.x - from.x), .y = from.y + along * (to.y - from.y) })) { return true; }
      }
    }
    // A corner of a keep-in zone under the outline leaves ground that is not allowed beside it, unless another keep-in
    // zone covers it.
    return std::ranges::any_of(zones, [&](const Zone& zone) {
      return zone.kind == ZoneKind::keep_in and std::ranges::any_of(zone.boundary, [&](Point corner) {
        return contains(outline, corner) and keep_in_clearance(zones, corner) <= 0.0;
      });
    });
  }
}// namespace

auto is_simple_polygon(std::span<const Point> boundary) -> bool
{
  const std::size_t count = boundary.size();
  if (count < 3) { return false; }
  double twice_area = 0.0;
  for (std::size_t i = 0; i < count; ++i) {
    const auto& a = boundary[i];
    const auto& b = boundary[(i + 1) % count];
    twice_area += a.x * b.y - b.x * a.y;
    for (std::size_t j = i + 2; j < count; ++j) {
      const bool neighbors = i == 0 and j + 1 == count;
      if (not neighbors and segments_meet(a, b, boundary[j], boundary[(j + 1) % count])) { return false; }
    }
  }
  constexpr double least_area = 1e-6;// [m²]
  return std::abs(0.5 * twice_area) > least_area;
}

auto clearance(std::span<const Zone> zones, Point point) -> double
{
  return std::min(keep_out_clearance(zones, point), keep_in_clearance(zones, point));
}

auto broken_zone(std::span<const Zone> zones, const Footprint& footprint, const Pose& pose, double margin)
  -> std::optional<ZoneKind>
{
  // The whole outline is within the circumscribed radius of base_link.
  if (clearance(zones, { .x = pose.x, .y = pose.y }) >= footprint.circumscribed_radius() + margin) { return std::nullopt; }
  const auto outline = outline_at(footprint, pose);
  if (breaks_keep_out(zones, outline, margin)) { return ZoneKind::keep_out; }
  if (breaks_keep_in(zones, outline, margin)) { return ZoneKind::keep_in; }
  return std::nullopt;
}

auto check_path(std::span<const Zone> zones, const Footprint& footprint, std::span<const Pose> poses, double margin)
  -> ZonePathCheck
{
  ZonePathCheck check;
  if (poses.empty()) { return check; }
  const bool starts_in_zone = broken_zone(zones, footprint, poses.front()).has_value();
  const auto at_start = broken_zone(zones, footprint, poses.front(), margin);
  bool leaving = at_start.has_value();
  double distance = 0.0;
  for (std::size_t i = 0; i < poses.size(); ++i) {
    if (i > 0) { distance += std::hypot(poses[i].x - poses[i - 1].x, poses[i].y - poses[i - 1].y); }
    const auto near = broken_zone(zones, footprint, poses[i], margin);
    if (leaving and not near) {
      leaving = false;
      check.clear_from = i;
    }
    const auto broken = not leaving ? near : starts_in_zone ? std::nullopt : broken_zone(zones, footprint, poses[i]);
    if (broken) {
      check.entry = ZoneEntry{ .pose = i, .distance = distance, .kind = *broken };
      return check;
    }
  }
  if (leaving) { check.entry = ZoneEntry{ .pose = 0, .distance = 0.0, .kind = *at_start }; }
  return check;
}

}// namespace costmap
