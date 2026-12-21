#pragma once

#include <array>
#include <expected>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "app/app_settings.hpp"
#include "app/waypoint_input.hpp"
#include "control/geodesy.hpp"
#include "costmap/zones.hpp"

namespace app {

// Zones as the operator gives them, in the frame of entry.
struct ZoneRequest
{
  struct Entry
  {
    std::string name;
    costmap::ZoneKind kind{ costmap::ZoneKind::keep_out };
    std::vector<std::array<double, 2>> corners;// x, y [m] in `map`, or latitude, longitude [deg] in `wgs84`
  };

  WaypointFrame frame{ WaypointFrame::map };
  std::vector<Entry> zones;
};

// Reads {"frame": "map" | "wgs84", "zones": [{"name", "kind": "keep_out" | "keep_in", "boundary": [[x, y], ...]}]}.
// `frame` is optional (map), and so is a name (the kind and the place in the list).
auto parse_zone_request(const nlohmann::json& body) -> std::expected<ZoneRequest, std::string>;

// The zones in `map`. An error names the zone whose boundary is not a simple polygon.
auto resolve_zones(const ZoneRequest& request, const control::MapFrame& map_frame)
  -> std::expected<std::vector<costmap::Zone>, std::string>;

// Makes `zones` the active zones of the settings, as the zone set `session`. The other zone sets stay as they are.
void declare_zones(AppSettings& settings, std::vector<costmap::Zone> zones);

// The zones as parse_zone_request reads them, in `map`.
auto zones_to_json(const std::vector<costmap::Zone>& zones) -> nlohmann::json;

}// namespace app
