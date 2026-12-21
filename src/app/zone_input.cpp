#include "app/zone_input.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <format>
#include <iterator>
#include <optional>
#include <utility>

namespace app {

using nlohmann::json;

namespace {
  constexpr auto session_set = "session";

  auto kind_name(costmap::ZoneKind kind) -> std::string
  {
    return kind == costmap::ZoneKind::keep_out ? "keep_out" : "keep_in";
  }

  auto parse_kind(const std::string& text) -> std::optional<costmap::ZoneKind>
  {
    if (text == "keep_out") { return costmap::ZoneKind::keep_out; }
    if (text == "keep_in") { return costmap::ZoneKind::keep_in; }
    return std::nullopt;
  }

  auto parse_corner(const json& pair, WaypointFrame frame) -> std::expected<std::array<double, 2>, std::string>
  {
    if (not pair.is_array() or pair.size() != 2 or not pair[0].is_number() or not pair[1].is_number()) {
      return std::unexpected("a corner must be a pair of numbers");
    }
    const std::array corner{ pair[0].get<double>(), pair[1].get<double>() };
    if (frame == WaypointFrame::wgs84) {
      return parse_geodetic_position(pair).transform([&](const auto&) { return corner; });
    }
    if (not std::isfinite(corner[0]) or not std::isfinite(corner[1])) { return std::unexpected("non-finite corner"); }
    return corner;
  }

  auto parse_zone(const json& zone, WaypointFrame frame, std::size_t number)
    -> std::expected<ZoneRequest::Entry, std::string>
  {
    if (not zone.is_object() or not zone.contains("boundary") or not zone.at("boundary").is_array()) {
      return std::unexpected("a zone is an object with a 'kind' and a 'boundary'");
    }
    const auto kind = parse_kind(zone.value("kind", std::string{}));
    if (not kind) { return std::unexpected("kind must be 'keep_out' or 'keep_in'"); }
    ZoneRequest::Entry entry{ .name = zone.value("name", std::string{}), .kind = *kind, .corners = {} };
    if (entry.name.empty()) { entry.name = std::format("{}_{}", kind_name(*kind), number); }
    for (const auto& pair : zone.at("boundary")) {
      auto corner = parse_corner(pair, frame);
      if (not corner) { return std::unexpected(std::move(corner).error()); }
      entry.corners.push_back(*corner);
    }
    return entry;
  }
}// namespace

auto parse_zone_request(const json& body) -> std::expected<ZoneRequest, std::string>
{
  if (not body.is_object() or not body.contains("zones") or not body.at("zones").is_array()) {
    return std::unexpected("expected an object with a list of 'zones'");
  }
  const auto frame = body.value("frame", std::string{ "map" });
  if (frame != "map" and frame != "wgs84") { return std::unexpected("frame must be 'map' or 'wgs84'"); }
  ZoneRequest request{ .frame = frame == "map" ? WaypointFrame::map : WaypointFrame::wgs84, .zones = {} };
  for (const auto& item : body.at("zones")) {
    const auto number = request.zones.size() + 1;
    auto zone = parse_zone(item, request.frame, number);
    if (not zone) { return std::unexpected(std::format("zone {}: {}", number, zone.error())); }
    request.zones.push_back(std::move(*zone));
  }
  return request;
}

auto resolve_zones(const ZoneRequest& request, const control::MapFrame& map_frame)
  -> std::expected<std::vector<costmap::Zone>, std::string>
{
  const auto in_map = [&](const std::array<double, 2>& corner) -> costmap::Point {
    if (request.frame == WaypointFrame::map) { return { .x = corner[0], .y = corner[1] }; }
    const auto point = map_frame.to_map({ .latitude_deg = corner[0], .longitude_deg = corner[1] });
    return { .x = point.x, .y = point.y };
  };
  std::vector<costmap::Zone> zones;
  for (const auto& entry : request.zones) {
    costmap::Zone zone{ .name = entry.name, .kind = entry.kind, .boundary = {} };
    std::ranges::transform(entry.corners, std::back_inserter(zone.boundary), in_map);
    if (not costmap::is_simple_polygon(zone.boundary)) {
      return std::unexpected(
        std::format("zone '{}': expected at least 3 corners of a polygon whose edges do not cross", zone.name));
    }
    zones.push_back(std::move(zone));
  }
  return zones;
}

void declare_zones(AppSettings& settings, std::vector<costmap::Zone> zones)
{
  std::erase_if(settings.zone_sets, [](const ZoneSet& set) { return set.name == session_set; });
  settings.zone_sets.push_back(
    { .name = session_set, .description = "the zones of the session", .zones = std::move(zones) });
  settings.zone_set = session_set;
}

auto zones_to_json(const std::vector<costmap::Zone>& zones) -> json
{
  json list = json::array();
  for (const auto& zone : zones) {
    json boundary = json::array();
    for (const auto& corner : zone.boundary) { boundary.push_back({ corner.x, corner.y }); }
    list.push_back({ { "name", zone.name }, { "kind", kind_name(zone.kind) }, { "boundary", std::move(boundary) } });
  }
  return list;
}

}// namespace app
