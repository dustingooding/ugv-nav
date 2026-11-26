#pragma once

#include <limits>
#include <span>
#include <vector>

namespace control {

struct Waypoint
{
  double x{};
  double y{};
};

struct PathPoint
{
  double x{};
  double y{};
  double yaw{};
  double curvature{};
  double distance{};
};

// A waypoint as interpolated by the path, with its exact arc length (unambiguous at self-crossings).
struct PathKnot
{
  double x{};
  double y{};
  double distance{};
};

// Arc-length parameterized centripetal Catmull-Rom spline through waypoints, stored as uniform samples.
class Path
{
public:
  static auto through_waypoints(std::span<const Waypoint> waypoints, bool closed, double spacing = 0.1) -> Path;

  [[nodiscard]] auto length() const -> double { return length_; }
  [[nodiscard]] auto is_closed() const -> bool { return closed_; }
  [[nodiscard]] auto spacing() const -> double { return spacing_; }
  [[nodiscard]] auto points() const -> std::span<const PathPoint> { return points_; }
  // Distinct waypoints in travel order (consecutive duplicates removed).
  [[nodiscard]] auto knots() const -> std::span<const PathKnot> { return knots_; }

  // Arc lengths are clamped for open paths and wrapped for closed paths.
  [[nodiscard]] auto sample(double distance) const -> PathPoint;

  // Closest arc length to (x, y). A negative search window searches the whole path.
  [[nodiscard]] auto project(double x, double y, double hint = 0.0, double search_window = -1.0) const -> double;

  [[nodiscard]] auto normalize_distance(double distance) const -> double;

private:
  Path(std::vector<PathPoint> points, std::vector<PathKnot> knots, double spacing, bool closed);

  [[nodiscard]] auto project_onto_segment(std::size_t index, double x, double y) const -> double;

  std::vector<PathPoint> points_;
  std::vector<PathKnot> knots_;
  double spacing_{};
  double length_{};
  bool closed_{};
};

}// namespace control
