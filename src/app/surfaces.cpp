#include "app/surfaces.hpp"

#include <algorithm>

namespace app {

using control::SurfaceField;

auto find_surface(const std::vector<SurfacePreset>& presets, std::string_view name) -> const SurfacePreset*
{
  const auto found = std::ranges::find(presets, name, &SurfacePreset::name);
  return found == presets.end() ? nullptr : &*found;
}

auto grip_scaled(SurfaceField surface, double scale) -> SurfaceField
{
  surface.grip *= scale;
  for (auto& patch : surface.patches) { patch.grip *= scale; }
  for (auto& strip : surface.strips) { strip.grip *= scale; }
  return surface;
}

}// namespace app
