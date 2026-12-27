#pragma once

#include <vector>

#include <Eigen/Core>

#include "control/vehicle_body.hpp"

namespace control {

// Local ground condition: multipliers on the nominal properties of the vehicle body.
struct SurfaceCondition
{
  double grip{ 1.0 };// scales traction μ: < 1 slick (wet, ice), > 1 more grip
  double drag{ 1.0 };// scales rolling resistance: > 1 sticky (mud)
};

// A circular region with a different surface condition. A Gaussian falloff blends it in (radius = standard deviation).
struct SurfacePatch
{
  double x{};
  double y{};
  double radius{ 10.0 };
  double grip{ 1.0 };
  double drag{ 1.0 };

  auto operator==(const SurfacePatch&) const -> bool = default;
};

// A strip along a line with a different surface condition, for example a stream or a muddy track. The condition is
// uniform over the width. A Gaussian falloff blends it in beside that (edge = standard deviation). The ends are round.
struct SurfaceStrip
{
  std::vector<Eigen::Vector2d> points;// the middle line [m]
  double width{ 2.0 };// [m]
  double edge{ 0.5 };// [m]
  double grip{ 1.0 };
  double drag{ 1.0 };

  auto operator==(const SurfaceStrip&) const -> bool = default;
};

// Surface condition that changes over the map frame: a base condition, then the patches, then the strips over them. It
// does not depend on the height field: flat ground can be slick and a hill can have good grip. Friction has an effect only when a force needs it.
struct SurfaceField
{
  double grip{ 1.0 };
  double drag{ 1.0 };
  std::vector<SurfacePatch> patches;
  std::vector<SurfaceStrip> strips{};

  [[nodiscard]] auto at(double x, double y) const -> SurfaceCondition;

  auto operator==(const SurfaceField&) const -> bool = default;
};

// The body on the given surface: the local condition scales μ and rolling resistance.
auto with_surface(VehicleBody body, const SurfaceCondition& condition) -> VehicleBody;

}// namespace control
