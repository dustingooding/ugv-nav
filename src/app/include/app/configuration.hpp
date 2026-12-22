#pragma once

#include <filesystem>
#include <string>
#include <vector>

#include "app/app_settings.hpp"
#include "app/scenarios.hpp"
#include "app/surfaces.hpp"
#include "app/terrains.hpp"
#include "config/fields.hpp"

namespace app {

// Where the configuration comes from, in the order that it applies.
struct ConfigSources
{
  // The directory of settings.json and of the vehicles/, terrains/, surfaces/, scenarios/, zone_sets/ and
  // sensor_sets/ directories.
  std::filesystem::path root;
  // Documents of the same shape as the configuration document, each merged in order (see config::merge).
  std::vector<std::filesystem::path> overlays;
  // "dotted.path=value" assignments, each merged in order after the overlays (see config::assignment_patch).
  std::vector<std::string> assignments;
};

// The configuration directory of the source tree.
auto shipped_config_root() -> std::filesystem::path;

// The configuration document: settings.json, with each file of vehicles/, terrains/, surfaces/, scenarios/,
// zone_sets/ and sensor_sets/ under the member of that name and the stem of the file ("vehicles": { "x_maxx": ... }),
// then the overlays and the assignments.
auto load_configuration_document(const ConfigSources& sources) -> config::Json;

// A vehicle from its document. Values that the document does not state are derived from the plant:
// - Ackermann model: the wheelbase and the steering limits. Skid-steer model: the track width and the side limits.
// - MPC: the longitudinal limits, the nominal grip (μ·g), the tire stiffness and the axle or side layout.
// - Ackermann speed profile: the turning radius of the rejoining turns (80% of full lock of the model) and the minimum
//   turning radius (full lock).
// - Speed profile: the turn tolerance of the planner, the waypoint tolerance of the guidance.
// A stated value always wins. `path` names the document in error messages.
auto resolve_vehicle(const config::Json& document, const std::string& path) -> Vehicle;

// The settings of a configuration document. Refuses unknown keys, and names that no preset has, with their paths.
auto settings_from_document(const config::Json& document) -> AppSettings;
// The settings from their sources: load_configuration_document, then settings_from_document.
auto load_settings(const ConfigSources& sources) -> AppSettings;
// The configuration document of the settings, with every value stated, the derived ones included. Loading it gives
// the same settings. Sampled elevation is not part of it.
auto settings_to_document(const AppSettings& settings) -> config::Json;

auto resolve_terrain(const std::string& name, const config::Json& document, const std::string& path) -> TerrainPreset;
auto resolve_surface(const std::string& name, const config::Json& document, const std::string& path) -> SurfacePreset;
auto resolve_scenario(const std::string& name, const config::Json& document, const std::string& path) -> Scenario;
// Refuses a zone whose boundary is not a simple polygon.
auto resolve_sensor_set(const std::string& name, const config::Json& document, const std::string& path)
  -> SensorSetPreset;
auto resolve_zone_set(const std::string& name, const config::Json& document, const std::string& path) -> ZoneSet;

}// namespace app
