#pragma once

#include <memory>
#include <vector>

#include "control/vehicle_body.hpp"

namespace control {

// Gaussian bump (positive height) or hollow (negative height) centered at (x, y). The radius is the standard deviation
// [m].
struct Hill
{
  double x{};
  double y{};
  double height{};
  double radius{ 10.0 };

  auto operator==(const Hill&) const -> bool = default;
};

// A straight cliff edge from (from_x, from_y) to (to_x, to_y), raised by `height` on its left (a negative height lowers
// the left side). Across the edge, the height changes over the `wall` width [m] with a smoothstep: the wall is steepest
// at the edge line, with slope 1.5 · height / wall. Past each end, a ramp takes the raised side back to the base over
// `ramp` [m], with the same smoothstep. The raised side reaches to infinity on the left, within the edge and its ramps.
// For the costmap, a wall of at least two cells keeps its steep middle in a sampled cell.
struct Escarpment
{
  double from_x{};
  double from_y{};
  double to_x{};
  double to_y{};
  double height{};
  double wall{ 1.0 };
  double ramp{ 10.0 };

  auto operator==(const Escarpment&) const -> bool = default;
};

// dh/dx (east) and dh/dy (north): rise over run.
struct SurfaceGradient
{
  double east{};
  double north{};
};

// A height field with regular spacing over the map frame, for example from a DEM. Row-major: sample (column, row) is at
// (origin_x + column · spacing, origin_y + row · spacing), stored at heights[row · columns + column]. Queries use
// bilinear interpolation in the covered area. Outside it, they clamp to the edge: past an edge, the ground
// keeps the height of the edge, with zero gradient across it.
struct HeightGrid
{
  double origin_x{};
  double origin_y{};
  double spacing{ 1.0 };
  int columns{};
  int rows{};
  std::vector<double> heights;

  [[nodiscard]] auto height(double x, double y) const -> double;
  [[nodiscard]] auto gradient(double x, double y) const -> SurfaceGradient;

  auto operator==(const HeightGrid&) const -> bool = default;
};

// Height field h(x, y) over the map frame: a constant grade, a sum of hills and escarpments, and an optional sampled
// height grid (a DEM) added on top.
// - It is smooth everywhere. The grade, hills and escarpments have analytic gradients. The grid gives continuous
//   bilinear height and gradient.
// - The plant and the linearization of the MPC both use the sum.
// - It does not model overhangs or contact geometry.
struct Terrain
{
  double grade_east{};// dh/dx of the base plane
  double grade_north{};// dh/dy of the base plane
  std::vector<Hill> hills;
  std::vector<Escarpment> escarpments{};
  std::shared_ptr<const HeightGrid> samples{};// optional sampled terrain, added to the analytic field

  [[nodiscard]] auto height(double x, double y) const -> double;
  [[nodiscard]] auto gradient(double x, double y) const -> SurfaceGradient;
  // Rise over run along heading `yaw` at (x, y). Positive is uphill.
  [[nodiscard]] auto slope_along(double x, double y, double yaw) const -> double;

  auto operator==(const Terrain&) const -> bool = default;
};

// In-plane (horizontal map) gravitational acceleration at (x, y): magnitude g·sin θ, in the direction of steepest
// descent. A point mass on the slope feels this lateral and longitudinal pull.
auto in_plane_gravity(const Terrain& terrain, double x, double y) -> SurfaceGradient;

}// namespace control
