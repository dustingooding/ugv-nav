#pragma once

#include <nlohmann/json.hpp>

#include "control/geodesy.hpp"
#include "control/surface.hpp"
#include "app/app_settings.hpp"
#include "app/knobs.hpp"

namespace app {

using control::MapFrame;
using control::SurfaceField;
using control::Terrain;

auto knobs_to_json(const KnobRegistry& registry, const AppSettings& settings) -> nlohmann::json;
auto frame_to_json(const AnySimulation& simulation, const MapFrame& map_frame, bool paused, int course_version)
  -> nlohmann::json;
// Heights sampled on a regular grid over `bounds` ({x_min, y_min, x_max, y_max}) for drawing. Row-major from y_min.
auto terrain_to_json(const Terrain& terrain, const std::string& name, int version) -> nlohmann::json;
// Grip sampled on a regular grid (same layout as terrain_to_json), to shade slick and sticky patches.
auto surface_to_json(const SurfaceField& surface, const std::string& name, int version) -> nlohmann::json;
auto course_to_json(const AnySimulation& simulation, const MapFrame& map_frame, int course_version) -> nlohmann::json;

}// namespace app
