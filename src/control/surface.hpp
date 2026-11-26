#pragma once

#include <vector>

#include "control/vehicle_body.hpp"

namespace control {

// Local ground condition: multipliers on the vehicle body's nominal properties.
struct SurfaceCondition
{
  double grip{ 1.0 };// scales traction μ: < 1 slick (wet/ice), > 1 extra grip
  double drag{ 1.0 };// scales rolling resistance: > 1 sticky (mud)
};

// A circular region of different surface condition, blended in by a Gaussian
// falloff (radius = standard deviation).
struct SurfacePatch
{
  double x{};
  double y{};
  double radius{ 10.0 };
  double grip{ 1.0 };
  double drag{ 1.0 };

  auto operator==(const SurfacePatch&) const -> bool = default;
};

// Spatially varying surface condition over the map frame: a base condition plus
// patches. Independent of the height field: flat ground can be slick, a hill
// can be grippy. Friction only bites when something demands force.
struct SurfaceField
{
  double grip{ 1.0 };
  double drag{ 1.0 };
  std::vector<SurfacePatch> patches;

  [[nodiscard]] auto at(double x, double y) const -> SurfaceCondition;

  auto operator==(const SurfaceField&) const -> bool = default;
};

// The body as it behaves on the given surface: μ and rolling resistance scaled
// by the local condition.
auto with_surface(VehicleBody body, const SurfaceCondition& condition) -> VehicleBody;

}// namespace control
