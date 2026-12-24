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

  // A smoothstep from 0 at `t` ≤ 0 to 1 at `t` ≥ 1, and its derivative.
  struct Step
  {
    double value{};
    double slope{};
  };

  auto smoothstep(double t) -> Step
  {
    if (t <= 0.0) { return { .value = 0.0, .slope = 0.0 }; }
    if (t >= 1.0) { return { .value = 1.0, .slope = 0.0 }; }
    return { .value = t * t * (3.0 - 2.0 * t), .slope = 6.0 * t * (1.0 - t) };
  }

  // The height of an escarpment at (x, y), and its gradient. The height is height · across · along:
  // - across: the smoothstep over the wall, from the low side to the left side of the edge,
  // - along: 1 between the ends, and the smoothstep of each ramp past them.
  struct Elevation
  {
    double height{};
    SurfaceGradient gradient{};
  };

  auto escarpment_elevation(const Escarpment& escarpment, double x, double y) -> Elevation
  {
    const double edge_x = escarpment.to_x - escarpment.from_x;
    const double edge_y = escarpment.to_y - escarpment.from_y;
    const double length = std::hypot(edge_x, edge_y);
    if (length <= 0.0) { return {}; }
    const double unit_x = edge_x / length;
    const double unit_y = edge_y / length;
    const double offset_x = x - escarpment.from_x;
    const double offset_y = y - escarpment.from_y;
    const double along_edge = offset_x * unit_x + offset_y * unit_y;
    const double left_of_edge = -offset_x * unit_y + offset_y * unit_x;

    const auto across = smoothstep(left_of_edge / escarpment.wall + 0.5);
    const double across_slope = across.slope / escarpment.wall;
    Step along{ .value = 1.0, .slope = 0.0 };
    if (along_edge < 0.0) {
      const auto ramp = smoothstep((along_edge + escarpment.ramp) / escarpment.ramp);
      along = { .value = ramp.value, .slope = ramp.slope / escarpment.ramp };
    } else if (along_edge > length) {
      const auto ramp = smoothstep((length + escarpment.ramp - along_edge) / escarpment.ramp);
      along = { .value = ramp.value, .slope = -ramp.slope / escarpment.ramp };
    }
    // d/d(left) along the left normal (−unit_y, unit_x), and d/d(along) along the edge (unit_x, unit_y).
    const double rate_left = escarpment.height * across_slope * along.value;
    const double rate_along = escarpment.height * across.value * along.slope;
    return { .height = escarpment.height * across.value * along.value,
      .gradient = { .east = -rate_left * unit_y + rate_along * unit_x, .north = rate_left * unit_x + rate_along * unit_y } };
  }

  // The cell the clamped coordinate falls in: its nodes and the fractional offset in [0, 1]. A coordinate on the last
  // node is in the last cell.
  struct Cell
  {
    int lower{};
    int upper{};
    double fraction{};
    bool covered{};// the coordinate is within the samples, so the height changes with it
  };

  auto locate(double coordinate, double origin, double spacing, int count) -> Cell
  {
    const double unclamped = (coordinate - origin) / spacing;
    const double position = std::clamp(unclamped, 0.0, static_cast<double>(count - 1));
    const int lower = std::min(static_cast<int>(position), std::max(count - 2, 0));
    const int upper = std::min(lower + 1, count - 1);
    return { .lower = lower, .upper = upper, .fraction = position - lower, .covered = position == unclamped };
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
  return { .east = cx.covered ? ((h10 - h00) + cy.fraction * cross) / spacing : 0.0,
    .north = cy.covered ? ((h01 - h00) + cx.fraction * cross) / spacing : 0.0 };
}

auto Terrain::height(double x, double y) const -> double
{
  double total = grade_east * x + grade_north * y;
  for (const auto& hill : hills) { total += hill_height(hill, x, y); }
  for (const auto& escarpment : escarpments) { total += escarpment_elevation(escarpment, x, y).height; }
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
  for (const auto& escarpment : escarpments) {
    const auto elevation = escarpment_elevation(escarpment, x, y);
    total.east += elevation.gradient.east;
    total.north += elevation.gradient.north;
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
