#include "app/terrains.hpp"

#include <algorithm>

namespace app {

using control::Terrain;

auto find_terrain(const std::vector<TerrainPreset>& presets, std::string_view name) -> const TerrainPreset*
{
  const auto found = std::ranges::find(presets, name, &TerrainPreset::name);
  return found == presets.end() ? nullptr : &*found;
}

auto scaled(Terrain terrain, double scale) -> Terrain
{
  terrain.grade_east *= scale;
  terrain.grade_north *= scale;
  for (auto& hill : terrain.hills) { hill.height *= scale; }
  for (auto& escarpment : terrain.escarpments) { escarpment.height *= scale; }
  return terrain;
}

}// namespace app
