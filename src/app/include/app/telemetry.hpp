#pragma once

#include <cstdint>
#include <optional>
#include <vector>

#include <nlohmann/json.hpp>

#include "control/geodesy.hpp"
#include "costmap/costmap.hpp"
#include "control/surface.hpp"
#include "app/app_settings.hpp"
#include "app/knobs.hpp"
#include "planning/route_gate.hpp"

namespace app {

using control::MapFrame;
using control::SurfaceField;
using control::Terrain;
using planning::RoutePreview;

auto knobs_to_json(const KnobRegistry& registry, const AppSettings& settings) -> nlohmann::json;
auto frame_to_json(const AnySimulation& simulation, const MapFrame& map_frame, bool paused, int course_version)
  -> nlohmann::json;
// Heights sampled on a regular grid over `bounds` ({x_min, y_min, x_max, y_max}) for drawing. Row-major from y_min.
auto terrain_to_json(const Terrain& terrain, const std::string& name, int version) -> nlohmann::json;
// Grip and drag sampled on a regular grid (same layout as terrain_to_json), to shade slick and sticky ground.
auto surface_to_json(const SurfaceField& surface, const std::string& name, int version) -> nlohmann::json;
// The grid of a costmap and the nav2 value of each cell (0-252 graded, 253 inscribed, 254 lethal, 255 unknown), row
// by row from the origin (see costmap::GridGeometry). `frame` is where the frame of the
// grid lies in `map`: x, y and yaw.
auto costmap_to_json(const costmap::Costmap& map, int version, const control::FrameTransform& frame = {})
  -> nlohmann::json;
// The version of a costmap that moves with the vehicle, such as the guidance's local map. It changes when the map
// moves, when its frame moves, when its cells change, and when the map comes or goes.
class MapWindowVersion
{
public:
  // Compares `map` (null: no map), whose frame lies at `frame` in the frame `map`, with the map of the last call, and
  // gives the version.
  auto observe(const costmap::Costmap* map, const control::FrameTransform& frame = {}) -> int;
  [[nodiscard]] auto version() const -> int { return version_; }

private:
  std::optional<costmap::GridGeometry> geometry_;
  control::FrameTransform frame_{};
  std::vector<std::uint8_t> values_;
  int version_{};
};
auto course_to_json(const AnySimulation& simulation, const MapFrame& map_frame, int course_version) -> nlohmann::json;
// Waypoints in the map frame and in wgs84, with their kinds.
auto waypoints_to_json(const std::vector<control::Waypoint>& waypoints, const MapFrame& map_frame) -> nlohmann::json;
// The preview of a route that waits for approval: the path with its planned speeds, the waypoints with their kinds,
// the planner's verdict with the place of the impasse, the length and the time.
auto preview_to_json(const RoutePreview& preview, const MapFrame& map_frame, double corridor = 0.0) -> nlohmann::json;

}// namespace app
