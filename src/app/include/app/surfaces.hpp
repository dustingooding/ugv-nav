#pragma once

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

// The preset of that name, or null.
auto find_surface(const std::vector<SurfacePreset>& presets, std::string_view name) -> const SurfacePreset*;

// Scales the grip of the base field and of the patches: < 1 is more slick, > 1 gives more grip.
auto grip_scaled(SurfaceField surface, double scale) -> SurfaceField;

}// namespace app
