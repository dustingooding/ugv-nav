#include "control/shifted_path.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>

#include "control/ground_in_frame.hpp"

namespace control {

namespace {
  // A point beside a path.
  struct PointBeside
  {
    PathPoint point;
    double stretch{};// [m] that the vehicle drives for each meter of the designated path
  };

  // The vehicle at `distance` along `designated`, with its shift. Empty past the center of a turn.
  auto beside(const Path& designated, const PathShift& shift, double distance) -> std::optional<PointBeside>
  {
    const auto on_path = designated.sample(distance);
    const auto [offset, slope, bend] = shift.at(distance);
    // The velocity along and across the path, for each meter of it, and how they change.
    const double along = 1.0 - on_path.curvature * offset;
    const double across = slope;
    if (along <= 0.0) { return std::nullopt; }
    const double along_change = -on_path.curvature_rate * offset - 2.0 * on_path.curvature * slope;
    const double across_change = bend + on_path.curvature * along;
    const double stretch = std::hypot(along, across);
    return PointBeside{ .point = { .x = on_path.x - offset * std::sin(on_path.yaw),
                          .y = on_path.y + offset * std::cos(on_path.yaw),
                          .yaw = on_path.yaw + std::atan2(across, along),
                          .curvature = (along * across_change - across * along_change) / std::pow(stretch, 3) },
      .stretch = stretch };
  }

  // `values` at `position`, counted in samples.
  auto interpolated(const std::vector<double>& values, double position) -> double
  {
    const double last = static_cast<double>(values.size() - 1);
    const auto index = std::min(static_cast<std::size_t>(std::clamp(position, 0.0, last)), values.size() - 2);
    return std::lerp(values[index], values[index + 1], std::clamp(position - static_cast<double>(index), 0.0, 1.0));
  }

  // Where the rising `values` reach `value`, counted in samples.
  auto position_of(const std::vector<double>& values, double value) -> double
  {
    const auto above = std::ranges::upper_bound(values, value);
    if (above == values.begin()) { return 0.0; }
    if (above == values.end()) { return static_cast<double>(values.size() - 1); }
    const auto below = std::prev(above);
    return static_cast<double>(below - values.begin()) + (value - *below) / (*above - *below);
  }
}// namespace

auto ShiftedPath::along(const Path& designated, const PathShift& shift, double start, double end)
  -> std::optional<ShiftedPath>
{
  if (not designated.is_closed()) { end = std::min(end, designated.length()); }
  const double length = std::max(end - start, 1e-3);
  const auto intervals = static_cast<std::size_t>(std::max(1.0, std::ceil(length / designated.spacing())));
  const double step = length / static_cast<double>(intervals);

  std::vector<double> driven{ 0.0 };// [m] at each step of the designated path
  double stretch_before = 0.0;
  for (std::size_t i = 0; i <= intervals; ++i) {
    const auto here = beside(designated, shift, start + static_cast<double>(i) * step);
    if (not here) { return std::nullopt; }
    if (i > 0) { driven.push_back(driven.back() + 0.5 * (stretch_before + here->stretch) * step); }
    stretch_before = here->stretch;
  }

  const auto pieces = static_cast<std::size_t>(std::max(1.0, std::ceil(driven.back() / designated.spacing())));
  const double spacing = driven.back() / static_cast<double>(pieces);
  std::vector<PathPoint> points;
  std::vector<double> designated_at;
  for (std::size_t i = 0; i <= pieces; ++i) {
    const double distance = start + step * position_of(driven, static_cast<double>(i) * spacing);
    const auto here = beside(designated, shift, distance);
    if (not here) { return std::nullopt; }
    points.push_back(here->point);
    designated_at.push_back(distance);
  }
  return ShiftedPath{ Path::through_points(std::move(points), spacing), std::move(designated_at) };
}

auto ShiftedPath::designated_distance(double driven) const -> double
{
  return interpolated(designated_, driven / path_.spacing());
}

auto ShiftedPath::driven_distance(double designated) const -> double
{
  return position_of(designated_, designated) * path_.spacing();
}

namespace {
  // Walks over a shifted path and checks the vehicle beside its designated path.
  class ShiftInspector
  {
  public:
    ShiftInspector(const ShiftedPath& shifted, const PathShift& shift, const ShiftChecks& checks)
      : shifted_{ shifted }, shift_{ shift }, checks_{ checks }
    {}

    [[nodiscard]] auto first_problem() const -> std::optional<ShiftProblem>
    {
      if (const auto turn = tight_turn()) { return turn; }
      if (const auto place = bad_place()) { return place; }
      if (const auto stop = impasse()) { return stop; }
      return too_fast();
    }

  private:
    [[nodiscard]] auto at(double driven, ShiftProblemKind kind) const -> ShiftProblem
    {
      return { .distance = shifted_.designated_distance(driven), .kind = kind };
    }

    [[nodiscard]] auto is_beside_path(double driven) const -> bool
    {
      const auto [offset, slope, bend] = shift_.at(shifted_.designated_distance(driven));
      return std::abs(offset) > 1e-6 or std::abs(slope) > 1e-6;
    }

    [[nodiscard]] auto tight_turn() const -> std::optional<ShiftProblem>
    {
      if (checks_.profile.min_turning_radius <= 0.0) { return std::nullopt; }
      const double most = 1.0 / checks_.profile.min_turning_radius + 1e-6;
      for (const auto& point : shifted_.path().points()) {
        if (std::abs(point.curvature) > most and is_beside_path(point.distance)) {
          return at(point.distance, ShiftProblemKind::tight_turn);
        }
      }
      return std::nullopt;
    }

    [[nodiscard]] auto bad_place() const -> std::optional<ShiftProblem>
    {
      const auto* map = checks_.local_costmap;
      if (not map and not checks_.zones) { return std::nullopt; }
      constexpr double zone_step = 0.25;// [m]
      const double step = map ? std::min(zone_step, 0.5 * map->geometry().resolution) : zone_step;
      const auto& path = shifted_.path();
      const int steps = std::max(1, static_cast<int>(std::ceil(path.length() / step)));
      for (int i = 0; i <= steps; ++i) {
        const double driven = path.length() * i / steps;
        if (not is_beside_path(driven)) { continue; }
        const auto point = path.sample(driven);
        if (const auto kind = problem_at({ .x = point.x, .y = point.y, .yaw = point.yaw })) { return at(driven, *kind); }
      }
      return std::nullopt;
    }

    [[nodiscard]] auto problem_at(const costmap::Pose& pose) const -> std::optional<ShiftProblemKind>
    {
      if (checks_.zones and checks_.zones->is_near_zone(pose, checks_.zone_margin)) { return ShiftProblemKind::zone; }
      if (not checks_.local_costmap) { return std::nullopt; }
      const auto in_odom = transformed(pose, checks_.map_to_odom);
      if (not is_on_map(in_odom)) { return ShiftProblemKind::off_map; }
      if (checks_.local_costmap->called_lethal(in_odom)) { return ShiftProblemKind::lethal_ground; }
      return std::nullopt;
    }

    [[nodiscard]] auto is_on_map(const costmap::Pose& pose) const -> bool
    {
      const auto& map = *checks_.local_costmap;
      const double reach = map.footprint().circumscribed_radius();
      return map.geometry().cell_at(pose.x - reach, pose.y - reach) and map.geometry().cell_at(pose.x + reach, pose.y + reach);
    }

    // Unlike find_impasse, it does not count on momentum: a vehicle that stops beside its path must get away again.
    [[nodiscard]] auto impasse() const -> std::optional<ShiftProblem>
    {
      if (not checks_.profile.ground) { return std::nullopt; }
      constexpr double crawl_speed = 0.5;// [m/s]
      const auto profile = on_passable_ground(checks_.profile);
      for (const auto& point : shifted_.path().points()) {
        if (not is_beside_path(point.distance)) { continue; }
        const bool starts =
          available_acceleration(profile, point, crawl_speed, profile.ground->drive_grip_margin) >= 0.0;
        if (not starts or available_deceleration(profile, point, crawl_speed) < 0.0) {
          return at(point.distance, ShiftProblemKind::impasse);
        }
      }
      return std::nullopt;
    }

    [[nodiscard]] auto too_fast() const -> std::optional<ShiftProblem>
    {
      constexpr double tolerance = 0.1;// [m/s] of the speed control
      const auto& profile = checks_.profile;
      const auto points = shifted_.path().points();
      double most = std::numeric_limits<double>::infinity();
      double limited_at = 0.0;// [m] the place that limits the speed before it
      for (std::size_t i = points.size(); i-- > 0;) {
        const double in_turn = curvature_limited_speed(points[i], profile);
        const double before = brakeable_speed(profile, points[i], most, shifted_.path().spacing());
        if (in_turn < before) { limited_at = points[i].distance; }
        most = std::min(in_turn, before);
      }
      const bool limits = most < profile.cruise_speed and is_beside_path(limited_at);
      if (checks_.speed <= most + tolerance or not limits) { return std::nullopt; }
      return at(limited_at, ShiftProblemKind::too_fast);
    }

    const ShiftedPath& shifted_;
    const PathShift& shift_;
    const ShiftChecks& checks_;
  };
}// namespace

auto problem_of(const Path& designated, const PathShift& shift, double start, double end, const ShiftChecks& checks)
  -> std::optional<ShiftProblem>
{
  const auto shifted = ShiftedPath::along(designated, shift, start, end);
  if (not shifted) { return ShiftProblem{ .distance = start, .kind = ShiftProblemKind::tight_turn }; }
  return ShiftInspector{ *shifted, shift, checks }.first_problem();
}

}// namespace control
