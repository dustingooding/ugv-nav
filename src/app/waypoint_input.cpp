#include "app/waypoint_input.hpp"

#include <cmath>
#include <string>

namespace app {

using control::GeodeticPosition;
using control::MapFrame;
using control::path_closure;
using control::Waypoint;

auto parse_geodetic_position(const nlohmann::json& pair) -> std::expected<GeodeticPosition, std::string>
{
  const GeodeticPosition position{ .latitude_deg = pair.at(0).get<double>(), .longitude_deg = pair.at(1).get<double>() };
  if (not std::isfinite(position.latitude_deg) or std::abs(position.latitude_deg) > 90.0) {
    return std::unexpected("latitude out of range: " + std::to_string(position.latitude_deg));
  }
  if (not std::isfinite(position.longitude_deg) or std::abs(position.longitude_deg) > 180.0) {
    return std::unexpected("longitude out of range: " + std::to_string(position.longitude_deg));
  }
  return position;
}

namespace {
  auto parse_map_point(const nlohmann::json& pair) -> std::expected<Waypoint, std::string>
  {
    const Waypoint point{ .x = pair.at(0).get<double>(), .y = pair.at(1).get<double>() };
    if (not std::isfinite(point.x) or not std::isfinite(point.y)) { return std::unexpected("non-finite waypoint"); }
    return point;
  }

  auto parse_frame(const std::string& text) -> std::expected<WaypointFrame, std::string>
  {
    if (text == "map") { return WaypointFrame::map; }
    if (text == "wgs84") { return WaypointFrame::wgs84; }
    return std::unexpected("frame must be 'map' or 'wgs84'");
  }

  // Adds each parsed point to `destination`. Stops at the first point that does not parse.
  template<typename Point>
  auto collect_points(const nlohmann::json& points,
    std::vector<Point>& destination,
    auto parse_point) -> std::expected<void, std::string>
  {
    for (const auto& pair : points) {
      auto point = parse_point(pair);
      if (not point) { return std::unexpected(std::move(point).error()); }
      destination.push_back(*std::move(point));
    }
    return {};
  }

  auto parse_optional_datum(const nlohmann::json& body) -> std::expected<std::optional<GeodeticPosition>, std::string>
  {
    if (not body.contains("datum") or body.at("datum").is_null()) { return std::nullopt; }
    return parse_geodetic_position(body.at("datum")).transform([](GeodeticPosition datum) { return std::optional{ datum }; });
  }
}// namespace

auto parse_waypoint_request(const nlohmann::json& body) -> std::expected<WaypointRequest, std::string>
{
  return parse_frame(body.value("frame", std::string{ "map" }))
    .and_then([&](WaypointFrame frame) -> std::expected<WaypointRequest, std::string> {
      WaypointRequest request;
      request.frame = frame;
      request.closure = path_closure(body.value("closed", false));

      const auto points = frame == WaypointFrame::map
                            ? collect_points(body.at("points"), request.map_points, parse_map_point)
                            : collect_points(body.at("points"), request.geodetic_points, parse_geodetic_position);
      if (not points) { return std::unexpected(points.error()); }

      return parse_optional_datum(body).transform([&](std::optional<GeodeticPosition> datum) {
        request.datum = datum;
        return std::move(request);
      });
    });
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

}// namespace app
