#pragma once

#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "control/terrain.hpp"

namespace control::app {

struct TerrainPreset
{
  std::string name;
  std::string description;
  Terrain terrain;
};

// Height fields laid out over the shared track footprint (roughly x -15..110 m, y -10..50 m).
auto terrain_presets() -> const std::vector<TerrainPreset>&;
auto find_terrain(std::string_view name) -> std::optional<TerrainPreset>;

// Scales every height and grade (0 = flat, 1 = as designed).
auto scaled(Terrain terrain, double scale) -> Terrain;

}// namespace control::app
