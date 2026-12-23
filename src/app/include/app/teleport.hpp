#pragma once

#include <expected>
#include <memory>
#include <string>

#include <nlohmann/json.hpp>

#include "app/app_settings.hpp"

namespace app {

// Another place on the earth for the vehicle, with the elevation of the ground there.
struct TeleportRequest
{
  GeodeticPosition position;
  std::shared_ptr<const HeightGrid> elevation;// in the map frame of the new place; null: the terrain preset alone
};

// Parses { "position": [lat_deg, lon_deg], "elevation": {a grid, see parse_height_grid} }. "elevation" is optional.
// Returns a message for a person when a value is invalid. Malformed json throws a json exception.
auto parse_teleport_request(const nlohmann::json& body) -> std::expected<TeleportRequest, std::string>;

// Puts the vehicle at rest at the origin of a map at the new place, in Park and with no command. The zones, the
// elevation and what the vehicle learned of the ground belong to the old place, so none of them comes along. An
// emergency stop stays engaged.
void teleport(AnySimulation& simulation, AppSettings& settings, const TeleportRequest& request);

}// namespace app
