#pragma once

#include <expected>
#include <optional>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "control/geodesy.hpp"
#include "control/path.hpp"

namespace control::app {

enum class WaypointFrame { map, wgs84 };

// A waypoint list as a client sends it, in either REP-105 frame:
//   { "frame": "map",   "points": [[x_east_m, y_north_m], ...], "closed": false }
//   { "frame": "wgs84", "points": [[lat_deg, lon_deg], ...],    "closed": false, "datum": [lat_deg, lon_deg] }
// "frame" defaults to map; "datum" is optional and only meaningful for wgs84 points.
struct WaypointRequest
{
  WaypointFrame frame{ WaypointFrame::map };
  std::vector<Waypoint> map_points;
  std::vector<GeodeticPosition> geodetic_points;
  PathClosure closure{ PathClosure::open };
  std::optional<GeodeticPosition> datum;
};

// Returns the parsed request, or a human-readable message for a semantically invalid one (unknown frame or
// out-of-range coordinate). Structurally malformed json (missing/mistyped fields) still throws a json exception.
auto parse_waypoint_request(const nlohmann::json& body) -> std::expected<WaypointRequest, std::string>;

struct ResolvedWaypoints
{
  std::vector<Waypoint> points;// map frame: east/north [m]
  MapFrame map_frame;// datum the points are expressed in
  bool datum_changed{ false };
};

// Geodetic points this far from the current datum move the datum to the first point.
inline constexpr double max_datum_range = 20'000.0;

// Converts a request to the map frame. Geodetic points use the request's datum if given, otherwise the current
// one, unless they lie beyond max_datum_range from it.
auto resolve_waypoints(const WaypointRequest& request, const MapFrame& current) -> ResolvedWaypoints;

// Parses [lat_deg, lon_deg], returning an error message when a coordinate is non-finite or out of range.
auto parse_geodetic_position(const nlohmann::json& pair) -> std::expected<GeodeticPosition, std::string>;

auto geodetic_to_json(const GeodeticPosition& position) -> nlohmann::json;

}// namespace control::app
