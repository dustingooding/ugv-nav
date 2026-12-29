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
//   { "frame": "map",   "points": [[x_east_m, y_north_m], ...], "closed": false, "datum": [lat_deg, lon_deg] }
//   { "frame": "wgs84", "points": [[lat_deg, lon_deg], ...],    "closed": false }
// "most_offset" is optional: how far to each side of the route the vehicle can go on cheaper ground, in metres, when that
// is less than the vehicle allows. 0 keeps it on the route.
// "frame" is map by default. "datum" is optional: the origin that map points are measured from. It does not change where
// wgs84 points are.
struct WaypointRequest
{
  WaypointFrame frame{ WaypointFrame::map };
  std::vector<Waypoint> map_points;
  std::vector<GeodeticPosition> geodetic_points;
  std::vector<control::WaypointKind> kinds;// one per point, in either frame
  PathClosure closure{ PathClosure::open };
  std::optional<GeodeticPosition> datum;
  std::optional<double> most_offset;// [m] see control::Course::set_most_offset
};

// Returns the parsed request, or a message for a person when the values are invalid (unknown frame or out-of-range
// coordinate). Malformed json (missing or wrong-type fields) throws a json exception.
auto parse_waypoint_request(const nlohmann::json& body) -> std::expected<WaypointRequest, std::string>;

// The points of a request on `map`. A route never changes the map of the vehicle: each point keeps its place on the
// earth. Map points with no datum are on `map` already.
auto resolve_waypoints(const WaypointRequest& request, const MapFrame& map) -> std::vector<Waypoint>;

// The map for a run that starts at the first point of this route, so that nothing is on a map yet: the one with the
// datum of the route, or `default_map`. For wgs84 points more than 20 km from the default datum, the datum is the first
// point.
auto map_of_route(const WaypointRequest& request, const MapFrame& default_map) -> MapFrame;

// Parses [lat_deg, lon_deg]. Returns an error message when a coordinate is not finite or is out of range.
auto parse_geodetic_position(const nlohmann::json& pair) -> std::expected<GeodeticPosition, std::string>;

auto geodetic_to_json(const GeodeticPosition& position) -> nlohmann::json;

}// namespace app
