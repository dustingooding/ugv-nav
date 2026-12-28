#pragma once

#include <limits>
#include <span>
#include <vector>

namespace control {

// How a waypoint counts. The path passes through both kinds, and the vehicle drives for both.
// - required: the vehicle must pass it within the waypoint tolerance. A turn that misses it makes the route impassable.
// - suggested: a breadcrumb that shapes the path. Its closest approach is recorded but not scored, and a turn that
//   misses it does not make the route impassable.
// - searched: a point on a leg between the operator's waypoints, from route search or to hold the shape of the
//   leg. It counts as a suggested waypoint, but the waypoint log does not record it.
enum class WaypointKind { required, suggested, searched };

struct Waypoint
{
  double x{};
  double y{};
  WaypointKind kind{ WaypointKind::required };
};

// Whether a waypoint list is an open path or a closed loop that returns to its start.
enum class PathClosure { open, closed };

// The waypoints that a path through `waypoints` has: consecutive waypoints at one place merge into the first of them.
auto distinct_waypoints(std::span<const Waypoint> waypoints, PathClosure closure) -> std::vector<Waypoint>;

[[nodiscard]] constexpr auto is_closed(PathClosure closure) -> bool { return closure == PathClosure::closed; }

[[nodiscard]] constexpr auto path_closure(bool closed) -> PathClosure
{
  return closed ? PathClosure::closed : PathClosure::open;
}

struct PathPoint
{
  double x{};
  double y{};
  double yaw{};
  double curvature{};
  double curvature_rate{};// [1/m²] change of curvature per meter along the path
  double distance{};
};

// A waypoint as the path interpolates it, with its exact arc length (no ambiguity at a self-crossing).
struct PathKnot
{
  double x{};
  double y{};
  double distance{};
  WaypointKind kind{ WaypointKind::required };
};

// Arc-length parameterized centripetal Catmull-Rom spline through waypoints, stored as uniform samples.
class Path
{
public:
  static auto through_waypoints(std::span<const Waypoint> waypoints, PathClosure closure, double spacing = 0.1) -> Path;

  // An open path without knots through `points`, which are `spacing` [m] apart along it. Their position, heading and
  // curvature stay. The change of curvature comes from the points.
  static auto through_points(std::vector<PathPoint> points, double spacing) -> Path;

  [[nodiscard]] auto length() const -> double { return length_; }
  [[nodiscard]] auto is_closed() const -> bool { return control::is_closed(closure_); }
  [[nodiscard]] auto spacing() const -> double { return spacing_; }
  [[nodiscard]] auto points() const -> std::span<const PathPoint> { return points_; }
  // Distinct waypoints in travel order, with consecutive duplicates removed.
  [[nodiscard]] auto knots() const -> std::span<const PathKnot> { return knots_; }

  // Arc lengths are clamped on an open path and wrapped on a closed path.
  [[nodiscard]] auto sample(double distance) const -> PathPoint;

  // The arc length nearest to (x, y). A negative search window searches the whole path.
  [[nodiscard]] auto project(double x, double y, double hint = 0.0, double search_window = -1.0) const -> double;

  // The arc length nearest to (x, y) of a vehicle heading along `yaw`. Of the points no more than `slack` farther than
  // the nearest point, it is the point whose heading is nearest to `yaw`. Where the path crosses itself, it is on the
  // branch along the heading.
  [[nodiscard]] auto project_along(double x, double y, double yaw, double slack) const -> double;

  [[nodiscard]] auto normalize_distance(double distance) const -> double;

  // The path that a vehicle drives when it follows this path and turns no tighter than `radius`. Where this path turns
  // no tighter than `radius`, the vehicle drives it as it is. Where it turns tighter, the vehicle turns at `radius`
  // and then comes back onto it. The knots keep their positions, and each knot's distance is where the vehicle passes
  // it. A closed path stays closed: the vehicle drives it until the second lap repeats the first. A radius of zero (a
  // vehicle that can pivot) returns this path.
  [[nodiscard]] auto within_turning_radius(double radius) const -> Path;

private:
  Path(std::vector<PathPoint> points, std::vector<PathKnot> knots, double spacing, PathClosure closure);

  [[nodiscard]] auto project_onto_segment(std::size_t index, double x, double y) const -> double;

  std::vector<PathPoint> points_;
  std::vector<PathKnot> knots_;
  double spacing_{};
  double length_{};
  PathClosure closure_{ PathClosure::open };
};

}// namespace control
