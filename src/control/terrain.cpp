#include "control/terrain.hpp"

#include <algorithm>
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

  // The cell the clamped coordinate falls in: lower node index and the fractional offset in [0, 1].
  struct Cell
  {
    int lower{};
    int upper{};
    double fraction{};
  };

  auto locate(double coordinate, double origin, double spacing, int count) -> Cell
  {
    const double position = std::clamp((coordinate - origin) / spacing, 0.0, static_cast<double>(count - 1));
    const int lower = std::clamp(static_cast<int>(std::floor(position)), 0, count - 1);
    const int upper = std::min(lower + 1, count - 1);
    return { .lower = lower, .upper = upper, .fraction = position - lower };
  }
}// namespace

auto HeightGrid::height(double x, double y) const -> double
{
  const Cell cx = locate(x, origin_x, spacing, columns);
  const Cell cy = locate(y, origin_y, spacing, rows);
  const auto at = [this](int column, int row) { return heights[row * columns + column]; };
  const double h00 = at(cx.lower, cy.lower), h10 = at(cx.upper, cy.lower);
  const double h01 = at(cx.lower, cy.upper), h11 = at(cx.upper, cy.upper);
  const double south = h00 + cx.fraction * (h10 - h00);
  const double north = h01 + cx.fraction * (h11 - h01);
  return south + cy.fraction * (north - south);
}

auto HeightGrid::gradient(double x, double y) const -> SurfaceGradient
{
  const Cell cx = locate(x, origin_x, spacing, columns);
  const Cell cy = locate(y, origin_y, spacing, rows);
  const auto at = [this](int column, int row) { return heights[row * columns + column]; };
  const double h00 = at(cx.lower, cy.lower), h10 = at(cx.upper, cy.lower);
  const double h01 = at(cx.lower, cy.upper), h11 = at(cx.upper, cy.upper);
  const double cross = h00 - h10 - h01 + h11;// bilinear cross term
  return { .east = ((h10 - h00) + cy.fraction * cross) / spacing,
    .north = ((h01 - h00) + cx.fraction * cross) / spacing };
}

auto Terrain::height(double x, double y) const -> double
{
  double total = grade_east * x + grade_north * y;
  for (const auto& hill : hills) { total += hill_height(hill, x, y); }
  if (samples) { total += samples->height(x, y); }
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
  if (samples) {
    const auto sampled = samples->gradient(x, y);
    total.east += sampled.east;
    total.north += sampled.north;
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
