#include <algorithm>
#include <map>
#include <optional>
#include <string>

#include "app/app_settings.hpp"
#include "control/ground_costmap.hpp"

namespace app {

namespace {
  template<typename Presets> auto confidence_of(const Presets& presets, const std::string& name) -> double
  {
    const auto found = std::ranges::find(presets, name, &std::ranges::range_value_t<Presets>::name);
    return found == presets.end() ? 0.0 : found->confidence;
  }

  auto terrain_confidence(const AppSettings& settings) -> double
  {
    return confidence_of(settings.terrains, settings.terrain);
  }

  // The ground that the vehicle senses near it: the active terrain and surface, with the confidence of their presets or
  // the local confidence of the settings.
  auto sensed_ground_of(const AppSettings& settings) -> std::map<std::string, costmap::GroundSource>
  {
    const auto& confidence = settings.costmap.local_confidence;
    return { { "terrain",
               control::terrain_source(active_terrain(settings), confidence.value_or(terrain_confidence(settings))) },
      { "surface",
        control::surface_source(
          active_surface(settings), confidence.value_or(confidence_of(settings.surfaces, settings.surface))) } };
  }

  auto active_speed_profile(const AppSettings& settings) -> SpeedProfileParams
  {
    return with_active_setup(
      settings, [&](const auto& setup) { return simulation_config(settings, setup).speed_profile; });
  }

  auto active_footprint(const AppSettings& settings) -> costmap::Footprint
  {
    return with_active_setup(settings, [](const auto& setup) { return control::footprint_of(setup.plant.chassis); });
  }
}// namespace

auto planner_world(const AppSettings& settings) -> planning::PlannerWorld
{
  planning::PlannerWorld world{ .ground = {},
    .vehicle = active_speed_profile(settings),
    .footprint = active_footprint(settings),
    .zones = active_zones(settings),
    .map = settings.costmap.planner,
    .learned = settings.costmap.learned.map };
  if (settings.terrain_aware_prediction) {
    world.ground["terrain"] = control::terrain_source(active_terrain(settings), terrain_confidence(settings));
    world.ground["surface"] = control::surface_source(
      mapped_surface(settings), confidence_of(settings.surfaces, mapped_surface_name(settings)));
  }
  return world;
}

auto local_map_of(const AppSettings& settings, costmap::Point place) -> std::optional<control::LocalMap>
{
  if (not settings.terrain_aware_prediction) { return std::nullopt; }
  const auto& map = settings.costmap.planner;
  return control::LocalMap{ sensed_ground_of(settings),
    active_speed_profile(settings),
    active_footprint(settings),
    { .size = settings.costmap.local_size,
      .resolution = map.resolution,
      .costmap = map.params,
      .ground = map.ground,
      .learned = settings.costmap.learned.map },
    place };
}

}// namespace app
