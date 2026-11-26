#include "control/terrain.hpp"

#include <cmath>

#include "control/vehicle_body.hpp"

namespace control {

namespace {
  auto hill_height(const Hill& hill, double x, double y) -> double
  {
    const double dx = x - hill.x;
    const double dy = y - hill.y;
    return hill.height * std::exp(-(dx * dx + dy * dy) / (2.0 * hill.radius * hill.radius));
  }
}// namespace

auto Terrain::height(double x, double y) const -> double
{
  double total = grade_east * x + grade_north * y;
  for (const auto& hill : hills) { total += hill_height(hill, x, y); }
  return total;
}

auto Terrain::gradient(double x, double y) const -> SurfaceGradient
{
  SurfaceGradient total{ .east = grade_east, .north = grade_north };
  for (const auto& hill : hills) {
    const double scale = -hill_height(hill, x, y) / (hill.radius * hill.radius);
    total.east += scale * (x - hill.x);
    total.north += scale * (y - hill.y);
  }
  return total;
}

auto Terrain::slope_along(double x, double y, double yaw) const -> double
{
  const auto slope = gradient(x, y);
  return slope.east * std::cos(yaw) + slope.north * std::sin(yaw);
}

auto in_plane_gravity(const Terrain& terrain, double x, double y) -> SurfaceGradient
{
  const auto slope = terrain.gradient(x, y);
  const double magnitude = std::hypot(slope.east, slope.north);
  if (magnitude < 1e-12) { return { .east = 0.0, .north = 0.0 }; }
  const double pull = standard_gravity * std::sin(std::atan(magnitude));
  return { .east = -pull * slope.east / magnitude, .north = -pull * slope.north / magnitude };
}

}// namespace control
