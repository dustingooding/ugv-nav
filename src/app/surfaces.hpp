#pragma once

#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "control/surface.hpp"

namespace control::app {

struct SurfacePreset
{
  std::string name;
  std::string description;
  SurfaceField surface;
};

// Friction fields over the scenario area, independent of the height field.
auto surface_presets() -> const std::vector<SurfacePreset>&;
auto find_surface(std::string_view name) -> std::optional<SurfacePreset>;

// Scales grip toward slicker (scale < 1) or grippier (> 1), base field and
// patches alike.
auto grip_scaled(SurfaceField surface, double scale) -> SurfaceField;

}// namespace control::app
