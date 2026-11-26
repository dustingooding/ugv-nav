#include "app/waypoint_input.hpp"

#include <cmath>
#include <stdexcept>
#include <string>

namespace control::app {

namespace {
}// namespace

auto parse_geodetic_position(const nlohmann::json& pair) -> GeodeticPosition
{
    const GeodeticPosition position{ .latitude_deg = pair.at(0).get<double>(), .longitude_deg = pair.at(1).get<double>() };
    if (not std::isfinite(position.latitude_deg) or std::abs(position.latitude_deg) > 90.0) {
      throw std::invalid_argument("latitude out of range: " + std::to_string(position.latitude_deg));
    }
    if (not std::isfinite(position.longitude_deg) or std::abs(position.longitude_deg) > 180.0) {
      throw std::invalid_argument("longitude out of range: " + std::to_string(position.longitude_deg));
    }
    return position;
}

namespace {
  auto parse_map_point(const nlohmann::json& pair) -> Waypoint
  {
    const Waypoint point{ .x = pair.at(0).get<double>(), .y = pair.at(1).get<double>() };
    if (not std::isfinite(point.x) or not std::isfinite(point.y)) { throw std::invalid_argument("non-finite waypoint"); }
    return point;
  }

  auto parse_frame(const std::string& text) -> WaypointFrame
  {
    if (text == "map") { return WaypointFrame::map; }
    if (text == "wgs84") { return WaypointFrame::wgs84; }
    throw std::invalid_argument("frame must be 'map' or 'wgs84'");
  }
}// namespace

auto parse_waypoint_request(const nlohmann::json& body) -> WaypointRequest
{
  WaypointRequest request;
  request.frame = parse_frame(body.value("frame", std::string{ "map" }));
  request.closed = body.value("closed", false);
  for (const auto& pair : body.at("points")) {
    if (request.frame == WaypointFrame::map) {
      request.map_points.push_back(parse_map_point(pair));
    } else {
      request.geodetic_points.push_back(parse_geodetic_position(pair));
    }
  }
  if (body.contains("datum") and not body.at("datum").is_null()) { request.datum = parse_geodetic_position(body.at("datum")); }
  return request;
}

auto resolve_waypoints(const WaypointRequest& request, const MapFrame& current) -> ResolvedWaypoints
{
  if (request.frame == WaypointFrame::map) {
    return { .points = request.map_points, .map_frame = current, .datum_changed = false };
  }

  const auto map_frame = request.datum ? MapFrame{ *request.datum }
                                   : datum_covering(request.geodetic_points, current, max_datum_range);
  ResolvedWaypoints resolved{ .points = {},
    .map_frame = map_frame,
    .datum_changed = map_frame.origin().latitude_deg != current.origin().latitude_deg
                     or map_frame.origin().longitude_deg != current.origin().longitude_deg };
  for (const auto& position : request.geodetic_points) { resolved.points.push_back(map_frame.to_map(position)); }
  return resolved;
}

auto geodetic_to_json(const GeodeticPosition& position) -> nlohmann::json
{
  return nlohmann::json::array({ position.latitude_deg, position.longitude_deg });
}

}// namespace control::app
