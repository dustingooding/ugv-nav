#pragma once

#include <vector>

#include "control/vehicle_body.hpp"

namespace control {

// Gaussian bump (positive height) or hollow (negative height) centred at (x,
// y); radius is the standard deviation [m].
struct Hill
{
  double x{};
  double y{};
  double height{};
  double radius{ 10.0 };

  auto operator==(const Hill&) const -> bool = default;
};

// dh/dx (east) and dh/dy (north): rise over run.
struct SurfaceGradient
{
  double east{};
  double north{};
};

// Height field h(x, y) over the map frame: a constant grade plus a sum of
// hills. Smooth everywhere with analytic gradients, so it can feed both the
// plant and the MPC's linearization. Overhangs and contact geometry are out of
// scope.
struct Terrain
{
  double grade_east{};// dh/dx of the base plane
  double grade_north{};// dh/dy of the base plane
  std::vector<Hill> hills;

  [[nodiscard]] auto height(double x, double y) const -> double;
  [[nodiscard]] auto gradient(double x, double y) const -> SurfaceGradient;
  // Rise over run when travelling with heading `yaw` through (x, y); positive =
  // uphill.
  [[nodiscard]] auto slope_along(double x, double y, double yaw) const -> double;

  auto operator==(const Terrain&) const -> bool = default;
};

// In-plane (horizontal map) gravitational acceleration at (x, y): magnitude
// g·sin θ, pointing in steepest descent. This is the lateral/longitudinal pull
// a point mass feels on the slope.
auto in_plane_gravity(const Terrain& terrain, double x, double y) -> SurfaceGradient;

}// namespace control
