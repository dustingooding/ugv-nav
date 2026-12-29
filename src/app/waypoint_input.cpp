#include "app/waypoint_input.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <string>
#include <utility>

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

  auto parse_kind(const std::string& text) -> std::expected<control::WaypointKind, std::string>
  {
    if (text == "required") { return control::WaypointKind::required; }
    if (text == "suggested") { return control::WaypointKind::suggested; }
    return std::unexpected("waypoint kind must be 'required' or 'suggested'");
  }

  // Adds each parsed point to `destination` and its kind to `kinds`. A point is a coordinate pair (a required
  // waypoint), or an object with the pair as "point" and an optional "kind". Stops at the first point that does not
  // parse.
  template<typename Point>
  auto collect_points(const nlohmann::json& points,
    std::vector<Point>& destination,
    std::vector<control::WaypointKind>& kinds,
    auto parse_point) -> std::expected<void, std::string>
  {
    for (const auto& entry : points) {
      const bool with_kind = entry.is_object();
      auto point = parse_point(with_kind ? entry.at("point") : entry);
      if (not point) { return std::unexpected(std::move(point).error()); }
      auto kind = parse_kind(with_kind ? entry.value("kind", std::string{ "required" }) : std::string{ "required" });
      if (not kind) { return std::unexpected(std::move(kind).error()); }
      destination.push_back(*std::move(point));
      kinds.push_back(*kind);
    }
    return {};
  }

  auto parse_optional_datum(const nlohmann::json& body) -> std::expected<std::optional<GeodeticPosition>, std::string>
  {
    if (not body.contains("datum") or body.at("datum").is_null()) { return std::nullopt; }
    return parse_geodetic_position(body.at("datum")).transform([](GeodeticPosition datum) { return std::optional{ datum }; });
  }

  auto parse_most_offset(const nlohmann::json& body) -> std::expected<std::optional<double>, std::string>
  {
    if (not body.contains("most_offset") or body.at("most_offset").is_null()) { return std::nullopt; }
    const auto& value = body.at("most_offset");
    if (not value.is_number() or value.get<double>() < 0.0) {
      return std::unexpected("most_offset must be a number of metres, 0 or more");
    }
    return value.get<double>();
  }
}// namespace

auto parse_waypoint_request(const nlohmann::json& body) -> std::expected<WaypointRequest, std::string>
{
  return parse_frame(body.value("frame", std::string{ "map" }))
    .and_then([&](WaypointFrame frame) -> std::expected<WaypointRequest, std::string> {
      WaypointRequest request;
      request.frame = frame;
      request.closure = path_closure(body.value("closed", false));

      const auto points =
        frame == WaypointFrame::map
          ? collect_points(body.at("points"), request.map_points, request.kinds, parse_map_point)
          : collect_points(body.at("points"), request.geodetic_points, request.kinds, parse_geodetic_position);
      if (not points) { return std::unexpected(points.error()); }

      const auto most_offset = parse_most_offset(body);
      if (not most_offset) { return std::unexpected(most_offset.error()); }
      request.most_offset = *most_offset;

      return parse_optional_datum(body).transform([&](std::optional<GeodeticPosition> datum) {
        request.datum = datum;
        return std::move(request);
      });
    });
}

namespace {
  // Gives each point its kind from the request. A point with no kind in the request is required.
  void apply_kinds(std::vector<Waypoint>& points, const std::vector<control::WaypointKind>& kinds)
  {
    for (std::size_t i = 0; i < points.size() and i < kinds.size(); ++i) { points[i].kind = kinds[i]; }
  }
}// namespace

auto resolve_waypoints(const WaypointRequest& request, const MapFrame& map) -> std::vector<Waypoint>
{
  std::vector<Waypoint> points;
  if (request.frame == WaypointFrame::wgs84) {
    std::ranges::transform(
      request.geodetic_points, std::back_inserter(points), [&](const auto& position) { return map.to_map(position); });
  } else if (request.datum) {
    const MapFrame stated{ *request.datum };
    std::ranges::transform(request.map_points, std::back_inserter(points), [&](const auto& point) {
      return map.to_map(stated.to_geodetic(point));
    });
  } else {
    points = request.map_points;
  }
  apply_kinds(points, request.kinds);
  return points;
}

auto map_of_route(const WaypointRequest& request, const MapFrame& default_map) -> MapFrame
{
  constexpr double max_range = 20'000.0;// [m]
  if (request.datum) { return MapFrame{ *request.datum }; }
  return datum_covering(request.geodetic_points, default_map, max_range);
}

auto geodetic_to_json(const GeodeticPosition& position) -> nlohmann::json
{
  return nlohmann::json::array({ position.latitude_deg, position.longitude_deg });
}

}// namespace app
