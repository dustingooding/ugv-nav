#pragma once

#include <string>
#include <string_view>
#include <vector>

#include "control/terrain.hpp"

namespace app {

using control::Terrain;

struct TerrainPreset
{
  std::string name;
  std::string description;
  Terrain terrain;
  double confidence{ 0.6 };// of the map in the traversability map: 0 (nothing known) to 1 (certain)
};

// The preset of that name, or null.
auto find_terrain(const std::vector<TerrainPreset>& presets, std::string_view name) -> const TerrainPreset*;

// Scales every height and grade (0 = flat, 1 = as designed).
auto scaled(Terrain terrain, double scale) -> Terrain;

}// namespace app
