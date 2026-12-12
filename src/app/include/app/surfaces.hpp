#pragma once

#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "control/surface.hpp"

namespace app {

using control::SurfaceField;

struct SurfacePreset
{
  std::string name;
  std::string description;
  SurfaceField surface;
};

// Friction fields over the scenario area. They do not depend on the height field.
auto surface_presets() -> const std::vector<SurfacePreset>&;
auto find_surface(std::string_view name) -> std::optional<SurfacePreset>;

// Scales the grip of the base field and of the patches: < 1 is more slick, > 1 gives more grip.
auto grip_scaled(SurfaceField surface, double scale) -> SurfaceField;

}// namespace app
