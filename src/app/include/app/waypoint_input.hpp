#pragma once

#include <expected>
#include <optional>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "control/geodesy.hpp"
#include "control/path.hpp"

namespace app {

using control::GeodeticPosition;
using control::MapFrame;
using control::PathClosure;
using control::Waypoint;

enum class WaypointFrame { map, wgs84 };

// A waypoint list as a client sends it, in either REP-105 frame:
//   { "frame": "map",   "points": [[x_east_m, y_north_m], ...], "closed": false }
//   { "frame": "wgs84", "points": [[lat_deg, lon_deg], ...],    "closed": false, "datum": [lat_deg, lon_deg] }
// "frame" is map by default. "datum" is optional and applies only to wgs84 points.
struct WaypointRequest
{
  WaypointFrame frame{ WaypointFrame::map };
  std::vector<Waypoint> map_points;
  std::vector<GeodeticPosition> geodetic_points;
  std::vector<control::WaypointKind> kinds;// one per point, in either frame
  PathClosure closure{ PathClosure::open };
  std::optional<GeodeticPosition> datum;
};

// Returns the parsed request, or a message for a person when the values are invalid (unknown frame or out-of-range
// coordinate). Malformed json (missing or wrong-type fields) throws a json exception.
auto parse_waypoint_request(const nlohmann::json& body) -> std::expected<WaypointRequest, std::string>;

struct ResolvedWaypoints
{
  std::vector<Waypoint> points;// map frame: east/north [m]
  MapFrame map_frame;// datum of the points
  bool datum_changed{ false };
};

// When geodetic points are this far from the current datum, the datum moves to the first point.
inline constexpr double max_datum_range = 20'000.0;

// Converts a request to the map frame. Geodetic points use the datum of the request if it has one, else the current
// datum. If they are farther than max_datum_range from that datum, the datum moves to the first point.
auto resolve_waypoints(const WaypointRequest& request, const MapFrame& current) -> ResolvedWaypoints;

// Parses [lat_deg, lon_deg]. Returns an error message when a coordinate is not finite or is out of range.
auto parse_geodetic_position(const nlohmann::json& pair) -> std::expected<GeodeticPosition, std::string>;

auto geodetic_to_json(const GeodeticPosition& position) -> nlohmann::json;

}// namespace app
