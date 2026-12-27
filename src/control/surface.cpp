#include "control/surface.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace control {

namespace {
  // [m] From `place` to the nearest point of the line through `points`. Infinite when there are no points.
  auto distance_to_line(const Eigen::Vector2d& place, const std::vector<Eigen::Vector2d>& points) -> double
  {
    if (points.empty()) { return std::numeric_limits<double>::infinity(); }
    double nearest = (place - points.front()).norm();
    for (std::size_t i = 1; i < points.size(); ++i) {
      const Eigen::Vector2d leg = points[i] - points[i - 1];
      const double length_squared = leg.squaredNorm();
      if (length_squared == 0.0) { continue; }
      const double along = std::clamp((place - points[i - 1]).dot(leg) / length_squared, 0.0, 1.0);
      nearest = std::min(nearest, (place - points[i - 1] - along * leg).norm());
    }
    return nearest;
  }

  // The share of the condition of a strip at `distance` from where it is uniform.
  auto falloff(double distance, double deviation) -> double
  {
    if (distance <= 0.0) { return 1.0; }
    return std::exp(-(distance * distance) / (2.0 * deviation * deviation));
  }

  void blend(SurfaceCondition& condition, double grip, double drag, double weight)
  {
    condition.grip += weight * (grip - condition.grip);
    condition.drag += weight * (drag - condition.drag);
  }
}// namespace

auto SurfaceField::at(double x, double y) const -> SurfaceCondition
{
  SurfaceCondition condition{ .grip = grip, .drag = drag };
  for (const auto& patch : patches) {
    const double dx = x - patch.x;
    const double dy = y - patch.y;
    const double weight = std::exp(-(dx * dx + dy * dy) / (2.0 * patch.radius * patch.radius));
    blend(condition, patch.grip, patch.drag, weight);
  }
  for (const auto& strip : strips) {
    const double beside = distance_to_line({ x, y }, strip.points) - 0.5 * strip.width;
    blend(condition, strip.grip, strip.drag, falloff(beside, strip.edge));
  }
  return condition;
}

auto with_surface(VehicleBody body, const SurfaceCondition& condition) -> VehicleBody
{
  body.traction_coefficient *= condition.grip;
  body.rolling_resistance *= condition.drag;
  return body;
}

}// namespace control
