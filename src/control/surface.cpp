#include "control/surface.hpp"

#include <cmath>

namespace control {

auto SurfaceField::at(double x, double y) const -> SurfaceCondition
{
  SurfaceCondition condition{ .grip = grip, .drag = drag };
  for (const auto& patch : patches) {
    const double dx = x - patch.x;
    const double dy = y - patch.y;
    const double weight = std::exp(-(dx * dx + dy * dy) / (2.0 * patch.radius * patch.radius));
    condition.grip += weight * (patch.grip - condition.grip);
    condition.drag += weight * (patch.drag - condition.drag);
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
