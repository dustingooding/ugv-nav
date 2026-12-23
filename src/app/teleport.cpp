#include "app/teleport.hpp"

#include <utility>
#include <variant>

#include "app/elevation_input.hpp"
#include "app/waypoint_input.hpp"
#include "app/zone_input.hpp"

namespace app {

auto parse_teleport_request(const nlohmann::json& body) -> std::expected<TeleportRequest, std::string>
{
  const auto position = parse_geodetic_position(body.at("position"));
  if (not position) { return std::unexpected(position.error()); }
  TeleportRequest request{ .position = *position, .elevation = nullptr };
  if (body.contains("elevation")) {
    auto grid = parse_height_grid(body.at("elevation"));
    if (not grid) { return std::unexpected(grid.error()); }
    request.elevation = std::make_shared<const HeightGrid>(std::move(*grid));
  }
  return request;
}

void teleport(AnySimulation& simulation, AppSettings& settings, const TeleportRequest& request)
{
  const bool stopped =
    std::visit([](const auto& active) { return active.guidance().status().emergency_stopped; }, simulation);
  settings.datum = request.position;
  settings.elevation_samples = request.elevation;
  declare_zones(settings, {});
  simulation = make_simulation(settings, {});
  std::visit(
    [&](auto& active) {
      active.set_gear(control::Gear::park);
      if (stopped) { active.emergency_stop(); }
    },
    simulation);
}

}// namespace app
