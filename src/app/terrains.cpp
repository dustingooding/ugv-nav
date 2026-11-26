#include "app/terrains.hpp"

#include <algorithm>

namespace control::app {

namespace {
  // A row of overlapping hills along y reads as a continuous ridge running
  // north-south at x = 50 m, straight across the middle of every track.
  auto ridge() -> Terrain
  {
    Terrain terrain;
    for (double y = -15.0; y <= 55.0; y += 10.0) { terrain.hills.push_back({ .x = 50.0, .y = y, .height = 1.2, .radius = 10.0 }); }
    return terrain;
  }
}// namespace

auto terrain_presets() -> const std::vector<TerrainPreset>&
{
  // Hills and hollows sit over the shared track footprint (core band x 0..100 m,
  // y 0..40 m) so each closed course runs through the terrain, not beside it.
  static const std::vector<TerrainPreset> all{
    { "flat", "Flat ground", {} },
    { "rolling_hills",
      "Rolling hills, grades up to ~15%",
      { .grade_east = 0.01,
        .hills = { { .x = 15, .y = 20, .height = 3.0, .radius = 12 },
          { .x = 50, .y = 5, .height = -2.5, .radius = 12 },
          { .x = 50, .y = 35, .height = 3.0, .radius = 13 },
          { .x = 80, .y = 18, .height = 2.5, .radius = 11 },
          { .x = 100, .y = 30, .height = -2.5, .radius = 12 },
          { .x = 30, .y = 42, .height = 2.5, .radius = 10 } } } },
    { "ridge", "North-south ridge across the middle at x = 50 m, ~18% flanks", ridge() },
    { "incline", "Constant 6% grade rising to the east, 3% to the north", { .grade_east = 0.06, .grade_north = 0.03, .hills = {} } },
    { "crater", "Bowl 6 m deep centred on the course at (50, 20)", { .hills = { { .x = 50, .y = 20, .height = -6.0, .radius = 18 } } } },
    { "steep_hill",
      "12 m hill on the course at (50, 20) with ~35% flanks: beyond the drive limits",
      { .hills = { { .x = 50, .y = 20, .height = 12.0, .radius = 12 } } } },
  };
  return all;
}

auto find_terrain(std::string_view name) -> std::optional<TerrainPreset>
{
  const auto& all = terrain_presets();
  const auto found = std::ranges::find(all, name, &TerrainPreset::name);
  if (found == all.end()) { return std::nullopt; }
  return *found;
}

auto scaled(Terrain terrain, double scale) -> Terrain
{
  terrain.grade_east *= scale;
  terrain.grade_north *= scale;
  for (auto& hill : terrain.hills) { hill.height *= scale; }
  return terrain;
}

}// namespace control::app
