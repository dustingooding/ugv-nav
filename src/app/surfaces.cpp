#include "app/surfaces.hpp"

#include <algorithm>

namespace app {

using control::SurfaceField;

auto surface_presets() -> const std::vector<SurfacePreset>&
{
  static const std::vector<SurfacePreset> all{
    { "dry", "Dry ground: full grip", {} },
    { "wet", "Wet: grip down to 55% everywhere", { .grip = 0.55, .drag = 1.0, .patches = {} } },
    { "ice",
      "Ice: grip ~15%, very low rolling resistance (long glides)",
      { .grip = 0.15, .drag = 0.3, .patches = {} } },
    { "mud", "Mud: grip ~45%, high rolling resistance (sticky)", { .grip = 0.45, .drag = 5.0, .patches = {} } },
    { "ice_patches",
      "Dry with slick ice patches on the course",
      { .grip = 1.0,
        .drag = 1.0,
        .patches = { { .x = 25, .y = 10, .radius = 7, .grip = 0.1, .drag = 0.3 },
          { .x = 70, .y = 25, .radius = 8, .grip = 0.12, .drag = 0.3 },
          { .x = 50, .y = 35, .radius = 6, .grip = 0.1, .drag = 0.3 } } } },
    { "mud_patches",
      "Dry with sticky mud patches on the course",
      { .grip = 1.0,
        .drag = 1.0,
        .patches = { { .x = 30, .y = 15, .radius = 8, .grip = 0.5, .drag = 6.0 },
          { .x = 80, .y = 22, .radius = 7, .grip = 0.5, .drag = 6.0 } } } },
  };
  return all;
}

auto find_surface(std::string_view name) -> std::optional<SurfacePreset>
{
  const auto& all = surface_presets();
  const auto found = std::ranges::find(all, name, &SurfacePreset::name);
  if (found == all.end()) { return std::nullopt; }
  return *found;
}

auto grip_scaled(SurfaceField surface, double scale) -> SurfaceField
{
  surface.grip *= scale;
  for (auto& patch : surface.patches) { patch.grip *= scale; }
  return surface;
}

}// namespace app
