#include "control/path.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <optional>
#include <stdexcept>
#include <utility>

#include "control/angles.hpp"

namespace control {

namespace {
  struct Point2
  {
    double x{};
    double y{};
  };

  auto operator+(Point2 a, Point2 b) -> Point2 { return { a.x + b.x, a.y + b.y }; }
  auto operator-(Point2 a, Point2 b) -> Point2 { return { a.x - b.x, a.y - b.y }; }
  auto operator*(double s, Point2 p) -> Point2 { return { s * p.x, s * p.y }; }
  auto norm(Point2 p) -> double { return std::hypot(p.x, p.y); }
  auto cross(Point2 a, Point2 b) -> double { return a.x * b.y - a.y * b.x; }

  auto lerp(Point2 a, Point2 b, double t0, double t1, double t) -> Point2
  {
    return ((t1 - t) / (t1 - t0)) * a + ((t - t0) / (t1 - t0)) * b;
  }

  // Centripetal Catmull-Rom segment between p1 and p2 (Barry-Goldman pyramidal formulation).
  struct CatmullRomSegment
  {
    Point2 p0, p1, p2, p3;

    [[nodiscard]] auto evaluate(double fraction) const -> Point2
    {
      constexpr double alpha = 0.5;
      const double t0 = 0.0;
      const double t1 = t0 + std::pow(norm(p1 - p0), alpha);
      const double t2 = t1 + std::pow(norm(p2 - p1), alpha);
      const double t3 = t2 + std::pow(norm(p3 - p2), alpha);
      const double t = t1 + fraction * (t2 - t1);

      const Point2 a1 = lerp(p0, p1, t0, t1, t);
      const Point2 a2 = lerp(p1, p2, t1, t2, t);
      const Point2 a3 = lerp(p2, p3, t2, t3, t);
      const Point2 b1 = lerp(a1, a2, t0, t2, t);
      const Point2 b2 = lerp(a2, a3, t1, t3, t);
      return lerp(b1, b2, t1, t2, t);
    }
  };

  struct DistinctWaypoints
  {
    std::vector<Point2> points;
    std::vector<WaypointKind> kinds;
  };

  auto merged_kind(WaypointKind first, WaypointKind second) -> WaypointKind
  {
    if (first == WaypointKind::required or second == WaypointKind::required) { return WaypointKind::required; }
    if (first == WaypointKind::suggested or second == WaypointKind::suggested) { return WaypointKind::suggested; }
    return WaypointKind::searched;
  }

  // Consecutive waypoints closer than the separation merge into the first of them. The merged waypoint is required
  // when any of them is.
  auto remove_consecutive_duplicates(std::span<const Waypoint> waypoints, PathClosure closure) -> DistinctWaypoints
  {
    constexpr double min_separation = 1e-3;
    DistinctWaypoints distinct;
    auto& points = distinct.points;
    auto& kinds = distinct.kinds;
    for (const auto& waypoint : waypoints) {
      const Point2 point{ waypoint.x, waypoint.y };
      if (points.empty() or norm(point - points.back()) > min_separation) {
        points.push_back(point);
        kinds.push_back(waypoint.kind);
      } else {
        kinds.back() = merged_kind(kinds.back(), waypoint.kind);
      }
    }
    if (is_closed(closure) and points.size() > 2 and norm(points.front() - points.back()) <= min_separation) {
      kinds.front() = merged_kind(kinds.front(), kinds.back());
      points.pop_back();
      kinds.pop_back();
    }
    return distinct;
  }

  auto build_segments(const std::vector<Point2>& points, PathClosure closure) -> std::vector<CatmullRomSegment>
  {
    const auto count = points.size();
    const auto at = [&](std::ptrdiff_t index) -> Point2 {
      if (is_closed(closure)) {
        const auto n = static_cast<std::ptrdiff_t>(count);
        return points[static_cast<std::size_t>(((index % n) + n) % n)];
      }
      if (index < 0) { return 2.0 * points.front() - points[1]; }
      if (std::cmp_greater_equal(index, count)) { return 2.0 * points.back() - points[count - 2]; }
      return points[static_cast<std::size_t>(index)];
    };

    const auto segment_count = static_cast<std::ptrdiff_t>(is_closed(closure) ? count : count - 1);
    std::vector<CatmullRomSegment> segments;
    for (std::ptrdiff_t i = 0; i < segment_count; ++i) {
      segments.push_back({ at(i - 1), at(i), at(i + 1), at(i + 2) });
    }
    return segments;
  }

  struct DenseCurve
  {
    std::vector<Point2> points;
    std::vector<double> cumulative_length;
    std::vector<std::size_t> knot_indices;// dense index of the start point of each segment, and of the last end point
  };

  auto densely_sample(const std::vector<CatmullRomSegment>& segments, double resolution) -> DenseCurve
  {
    DenseCurve curve{ .points = { segments.front().p1 }, .cumulative_length = { 0.0 }, .knot_indices = { 0 } };
    for (const auto& segment : segments) {
      const int steps = std::max(10, static_cast<int>(std::ceil(norm(segment.p2 - segment.p1) / resolution)));
      for (int step = 1; step <= steps; ++step) {
        const Point2 point = segment.evaluate(static_cast<double>(step) / steps);
        curve.cumulative_length.push_back(curve.cumulative_length.back() + norm(point - curve.points.back()));
        curve.points.push_back(point);
      }
      curve.knot_indices.push_back(curve.points.size() - 1);
    }
    return curve;
  }

  auto resample_uniformly(const DenseCurve& curve, double spacing) -> std::pair<std::vector<Point2>, double>
  {
    const auto& dense = curve.points;
    const auto& cumulative = curve.cumulative_length;
    const double length = cumulative.back();
    const auto intervals = std::max<std::size_t>(1, static_cast<std::size_t>(std::ceil(length / spacing)));
    const double uniform_spacing = length / static_cast<double>(intervals);

    std::vector<Point2> uniform;
    std::size_t dense_index = 1;
    for (std::size_t j = 0; j <= intervals; ++j) {
      const double target = std::min(static_cast<double>(j) * uniform_spacing, length);
      while (dense_index < dense.size() - 1 and cumulative[dense_index] < target) { ++dense_index; }
      const double span = cumulative[dense_index] - cumulative[dense_index - 1];
      const double t = span > 0.0 ? (target - cumulative[dense_index - 1]) / span : 0.0;
      uniform.push_back(dense[dense_index - 1] + t * (dense[dense_index] - dense[dense_index - 1]));
    }
    return { uniform, uniform_spacing };
  }

  // The knots of the curve, with the kinds of the waypoints. The last waypoint of an open path is required: the
  // arrival at the end of the route uses it.
  auto extract_knots(const DenseCurve& curve, PathClosure closure, const std::vector<WaypointKind>& kinds)
    -> std::vector<PathKnot>
  {
    std::vector<PathKnot> knots;
    std::ranges::transform(curve.knot_indices, std::back_inserter(knots), [&](std::size_t index) {
      return PathKnot{ .x = curve.points[index].x, .y = curve.points[index].y, .distance = curve.cumulative_length[index] };
    });
    if (is_closed(closure)) { knots.pop_back(); }// the closing knot is the same as the first
    for (std::size_t i = 0; i < knots.size(); ++i) { knots[i].kind = kinds[i]; }
    if (not is_closed(closure)) { knots.back().kind = WaypointKind::required; }
    return knots;
  }

  // Signed curvature of the circle through three points.
  auto menger_curvature(Point2 a, Point2 b, Point2 c) -> double
  {
    const double denominator = norm(b - a) * norm(c - b) * norm(c - a);
    return denominator > 1e-12 ? 2.0 * cross(b - a, c - a) / denominator : 0.0;
  }

  // The change of curvature along the path, as the difference of the curvatures over a baseline centered on each point.
  // The curvature of the spline changes at a waypoint in a short distance. The steering lag spreads that change over
  // about the baseline.
  void add_curvature_rate(std::vector<PathPoint>& points, double spacing, PathClosure closure)
  {
    constexpr double rate_baseline = 2.0;// [m]
    const auto last = static_cast<std::ptrdiff_t>(points.size()) - 1;
    const auto half = std::max<std::ptrdiff_t>(1, std::lround(0.5 * rate_baseline / spacing));
    const auto curvature_at = [&](std::ptrdiff_t index) {
      if (is_closed(closure)) { return points[static_cast<std::size_t>(((index % last) + last) % last)].curvature; }
      return points[static_cast<std::size_t>(std::clamp<std::ptrdiff_t>(index, 0, last))].curvature;
    };
    std::vector<double> rates;
    for (std::ptrdiff_t i = 0; i <= last; ++i) {
      const std::ptrdiff_t ahead = is_closed(closure) ? i + half : std::min(i + half, last);
      const std::ptrdiff_t behind = is_closed(closure) ? i - half : std::max<std::ptrdiff_t>(i - half, 0);
      const double span = static_cast<double>(ahead - behind) * spacing;
      rates.push_back(span > 0.0 ? (curvature_at(ahead) - curvature_at(behind)) / span : 0.0);
    }
    for (std::size_t i = 0; i < points.size(); ++i) { points[i].curvature_rate = rates[i]; }
  }

  auto annotate_geometry(const std::vector<Point2>& uniform, double spacing, PathClosure closure) -> std::vector<PathPoint>
  {
    const auto last = static_cast<std::ptrdiff_t>(uniform.size()) - 1;
    const auto at = [&](std::ptrdiff_t index) -> Point2 {
      if (is_closed(closure)) { return uniform[static_cast<std::size_t>(((index % last) + last) % last)]; }
      return uniform[static_cast<std::size_t>(std::clamp<std::ptrdiff_t>(index, 0, last))];
    };

    constexpr double curvature_baseline = 0.5;
    const auto offset = std::max<std::ptrdiff_t>(1, std::lround(curvature_baseline / spacing));

    std::vector<PathPoint> points;
    double previous_yaw = 0.0;
    for (std::ptrdiff_t i = 0; i <= last; ++i) {
      const Point2 tangent = at(i + 1) - at(i - 1);
      double yaw = std::atan2(tangent.y, tangent.x);
      if (i > 0) { yaw = unwrap_near(yaw, previous_yaw); }
      previous_yaw = yaw;

      const auto center = is_closed(closure) ? i : std::clamp(i, offset, std::max(offset, last - offset));
      const double curvature = menger_curvature(at(center - offset), at(center), at(center + offset));

      points.push_back({ .x = uniform[static_cast<std::size_t>(i)].x,
        .y = uniform[static_cast<std::size_t>(i)].y,
        .yaw = yaw,
        .curvature = curvature,
        .distance = static_cast<double>(i) * spacing });
    }
    add_curvature_rate(points, spacing, closure);
    return points;
  }
}// namespace

auto distinct_waypoints(std::span<const Waypoint> waypoints, PathClosure closure) -> std::vector<Waypoint>
{
  const auto [points, kinds] = remove_consecutive_duplicates(waypoints, closure);
  std::vector<Waypoint> distinct;
  for (std::size_t i = 0; i < points.size(); ++i) {
    distinct.push_back({ .x = points[i].x, .y = points[i].y, .kind = kinds[i] });
  }
  return distinct;
}

auto Path::through_waypoints(std::span<const Waypoint> waypoints, PathClosure closure, double spacing) -> Path
{
  const auto [points, kinds] = remove_consecutive_duplicates(waypoints, closure);
  if (points.size() < 2) { throw std::invalid_argument("a path needs at least two distinct waypoints"); }
  // A loop needs three distinct points. With fewer, the path is open.
  const auto loop = control::is_closed(closure) and points.size() >= 3 ? PathClosure::closed : PathClosure::open;

  constexpr double dense_fraction = 0.05;
  const auto dense = densely_sample(build_segments(points, loop), spacing * dense_fraction);
  const auto [uniform, uniform_spacing] = resample_uniformly(dense, spacing);
  return Path{ annotate_geometry(uniform, uniform_spacing, loop), extract_knots(dense, loop, kinds), uniform_spacing, loop };
}

auto Path::through_points(std::vector<PathPoint> points, double spacing) -> Path
{
  if (points.size() < 2) { throw std::invalid_argument("a path needs at least two points"); }
  for (std::size_t i = 0; i < points.size(); ++i) { points[i].distance = static_cast<double>(i) * spacing; }
  add_curvature_rate(points, spacing, PathClosure::open);
  return Path{ std::move(points), {}, spacing, PathClosure::open };
}

Path::Path(std::vector<PathPoint> points, std::vector<PathKnot> knots, double spacing, PathClosure closure)
  : points_{ std::move(points) }, knots_{ std::move(knots) }, spacing_{ spacing }, length_{ points_.back().distance },
    closure_{ closure }
{}

auto Path::normalize_distance(double distance) const -> double
{
  if (is_closed()) {
    const double wrapped = std::fmod(distance, length_);
    return wrapped < 0.0 ? wrapped + length_ : wrapped;
  }
  return std::clamp(distance, 0.0, length_);
}

namespace {
  // The follower comes back onto the path like a critically damped system over this length per turning radius.
  constexpr double rejoin_length_per_radius = 0.5;
  constexpr double follower_step = 0.02;// [m]

  // Ends a recorded lap at its first point.
  auto close_loop(DenseCurve trace) -> DenseCurve
  {
    trace.points.back() = trace.points.front();
    const auto last = trace.points.size() - 1;
    trace.cumulative_length[last] = trace.cumulative_length[last - 1] + norm(trace.points[last] - trace.points[last - 1]);
    return trace;
  }

  // The index of the point of a closed loop nearest to `knot`.
  auto nearest_point(const DenseCurve& loop, const PathKnot& knot) -> std::size_t
  {
    const Point2 target{ knot.x, knot.y };
    std::size_t nearest = 0;
    for (std::size_t i = 1; i + 1 < loop.points.size(); ++i) {
      if (norm(loop.points[i] - target) < norm(loop.points[nearest] - target)) { nearest = i; }
    }
    return nearest;
  }

  // The same closed loop, started at its point `nearest`.
  auto start_at(const DenseCurve& loop, std::size_t nearest) -> DenseCurve
  {
    const auto unique = loop.points.size() - 1;
    DenseCurve rotated{ .points = { loop.points[nearest] }, .cumulative_length = { 0.0 }, .knot_indices = {} };
    for (std::size_t step = 1; step <= unique; ++step) {
      const Point2 point = loop.points[(nearest + step) % unique];
      rotated.cumulative_length.push_back(rotated.cumulative_length.back() + norm(point - rotated.points.back()));
      rotated.points.push_back(point);
    }
    return rotated;
  }

  // A vehicle that follows a path and turns no tighter than a radius: its curvature is the path's curvature, corrected
  // for the lateral and heading errors, and at most that of the radius.
  struct PathFollower
  {
    double x{};
    double y{};
    double yaw{};

    [[nodiscard]] auto curvature_toward(const PathPoint& target, double max_curvature) const -> double
    {
      const double rejoin_length = rejoin_length_per_radius / max_curvature;
      const double lateral_error = -(x - target.x) * std::sin(target.yaw) + (y - target.y) * std::cos(target.yaw);
      const double heading_error = wrap_angle(yaw - target.yaw);
      const double curvature =
        target.curvature - 2.0 * heading_error / rejoin_length - lateral_error / (rejoin_length * rejoin_length);
      return std::clamp(curvature, -max_curvature, max_curvature);
    }

    // Drives `distance` along an arc of `curvature`.
    void drive(double curvature, double distance)
    {
      const double turn = curvature * distance;
      if (std::abs(turn) < 1e-9) {
        x += distance * std::cos(yaw);
        y += distance * std::sin(yaw);
      } else {
        x += (std::sin(yaw + turn) - std::sin(yaw)) / curvature;
        y += (std::cos(yaw) - std::cos(yaw + turn)) / curvature;
      }
      yaw += turn;
    }
  };
}// namespace

auto Path::within_turning_radius(double radius) const -> Path
{
  if (radius <= 0.0) { return *this; }
  const double max_curvature = 1.0 / radius;
  const bool too_tight =
    std::ranges::any_of(points_, [&](const PathPoint& point) { return std::abs(point.curvature) > max_curvature; });
  if (not too_tight) { return *this; }

  // A closed path is driven for two laps. The second lap starts from where the first lap left the vehicle, and it is
  // the path that the vehicle drives every lap.
  const double recorded_from = is_closed() ? length_ : 0.0;
  const double recorded_to = is_closed() ? 2.0 * length_ : length_;
  const double search_window = radius + 1.0;
  const double driven_limit = 2.0 * recorded_to + 20.0 * radius;

  const auto& start = points_.front();
  PathFollower follower{ .x = start.x, .y = start.y, .yaw = start.yaw };
  double projected = 0.0;
  double progress = 0.0;
  DenseCurve trace;
  std::vector<std::optional<double>> knot_passes(knots_.size());
  std::size_t next_knot = 0;
  for (double driven = 0.0; driven < driven_limit; driven += follower_step) {
    const double next = project(follower.x, follower.y, projected, search_window);
    progress += is_closed() ? std::remainder(next - projected, length_) : next - projected;
    projected = next;

    if (progress >= recorded_from) {
      const Point2 here{ follower.x, follower.y };
      const double traced = trace.points.empty() ? 0.0 : trace.cumulative_length.back() + norm(here - trace.points.back());
      trace.cumulative_length.push_back(traced);
      trace.points.push_back(here);
      while (next_knot < knots_.size() and progress >= recorded_from + knots_[next_knot].distance) {
        knot_passes[next_knot++] = trace.cumulative_length.back();
      }
    }
    const bool at_open_end = not is_closed() and projected >= length_ - 1e-9;
    if (progress >= recorded_to or at_open_end) { break; }

    follower.drive(follower.curvature_toward(sample(projected), max_curvature), follower_step);
  }
  double start_shift = 0.0;
  if (is_closed()) {
    trace = close_loop(std::move(trace));
    const auto first_knot = nearest_point(trace, knots_.front());
    start_shift = trace.cumulative_length[first_knot];
    trace = start_at(trace, first_knot);
  }

  const auto [uniform, uniform_spacing] = resample_uniformly(trace, spacing_);
  auto driven_points = annotate_geometry(uniform, uniform_spacing, closure_);
  for (auto& point : driven_points) { point.curvature = std::clamp(point.curvature, -max_curvature, max_curvature); }
  add_curvature_rate(driven_points, uniform_spacing, closure_);

  const Path unplaced{ driven_points, {}, uniform_spacing, closure_ };
  std::vector<PathKnot> driven_knots;
  for (std::size_t i = 0; i < knots_.size(); ++i) {
    const auto& knot = knots_[i];
    const bool seam = is_closed() and i == 0;
    const double passed = seam              ? 0.0
                          : knot_passes[i] ? unplaced.project(knot.x, knot.y, *knot_passes[i] - start_shift, radius)
                                           : unplaced.project(knot.x, knot.y);
    driven_knots.push_back({ .x = knot.x, .y = knot.y, .distance = passed, .kind = knot.kind });
  }
  return Path{ std::move(driven_points), std::move(driven_knots), uniform_spacing, closure_ };
}

auto Path::sample(double distance) const -> PathPoint
{
  const double s = normalize_distance(distance);
  const auto last_segment = points_.size() - 2;
  const auto index = std::min(static_cast<std::size_t>(s / spacing_), last_segment);
  const auto& a = points_[index];
  const auto& b = points_[index + 1];
  const double t = std::clamp((s - a.distance) / spacing_, 0.0, 1.0);

  return PathPoint{ .x = a.x + t * (b.x - a.x),
    .y = a.y + t * (b.y - a.y),
    .yaw = a.yaw + t * (unwrap_near(b.yaw, a.yaw) - a.yaw),
    .curvature = a.curvature + t * (b.curvature - a.curvature),
    .curvature_rate = a.curvature_rate + t * (b.curvature_rate - a.curvature_rate),
    .distance = s };
}

auto Path::project_onto_segment(std::size_t index, double x, double y) const -> double
{
  const auto& a = points_[index];
  const auto& b = points_[index + 1];
  const double dx = b.x - a.x;
  const double dy = b.y - a.y;
  const double length_squared = dx * dx + dy * dy;
  const double t = length_squared > 0.0 ? std::clamp(((x - a.x) * dx + (y - a.y) * dy) / length_squared, 0.0, 1.0) : 0.0;
  return a.distance + t * spacing_;
}

auto Path::project_along(double x, double y, double yaw, double slack) const -> double
{
  const auto distance_to = [&](const PathPoint& point) { return std::hypot(point.x - x, point.y - y); };
  const double nearest = distance_to(*std::ranges::min_element(points_, {}, distance_to));

  const PathPoint* best = &points_.front();
  double best_alignment = -std::numeric_limits<double>::infinity();
  for (const auto& point : points_) {
    if (distance_to(point) > nearest + slack) { continue; }
    const double alignment = std::cos(point.yaw - yaw);
    if (alignment > best_alignment) {
      best_alignment = alignment;
      best = &point;
    }
  }
  // The nearest point of the branch is no farther along the path from `best` than twice the distance to `best`.
  return project(x, y, best->distance, 2.0 * distance_to(*best) + spacing_);
}

auto Path::project(double x, double y, double hint, double search_window) const -> double
{
  const auto squared_distance_at = [&](double s) {
    const auto point = sample(s);
    return (point.x - x) * (point.x - x) + (point.y - y) * (point.y - y);
  };

  double begin = 0.0;
  double end = length_;
  if (search_window >= 0.0) {
    begin = hint - search_window;
    end = hint + search_window;
    if (not is_closed()) {
      begin = std::max(begin, 0.0);
      end = std::min(end, length_);
    }
  }

  double best_s = normalize_distance(begin);
  double best_distance = squared_distance_at(best_s);
  for (double s = begin; s <= end; s += spacing_) {
    const double candidate = squared_distance_at(s);
    if (candidate < best_distance) {
      best_distance = candidate;
      best_s = normalize_distance(s);
    }
  }

  // The closest point is on the segment of the best sample or on a segment next to it. On a closed path, the segments
  // next to the seam are the first and the last segment.
  const std::size_t last_segment = points_.size() - 2;
  const auto index = std::min(static_cast<std::size_t>(best_s / spacing_), last_segment);
  double refined = project_onto_segment(index, x, y);
  const auto try_segment = [&](std::size_t segment) {
    const double candidate = project_onto_segment(segment, x, y);
    if (squared_distance_at(candidate) < squared_distance_at(refined)) { refined = candidate; }
  };
  if (index > 0) {
    try_segment(index - 1);
  } else if (is_closed()) {
    try_segment(last_segment);
  }
  if (index < last_segment) {
    try_segment(index + 1);
  } else if (is_closed()) {
    try_segment(0);
  }
  return normalize_distance(refined);
}

}// namespace control
