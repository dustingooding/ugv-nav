#include <algorithm>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>

#include "app/app_settings.hpp"
#include "control/ground_costmap.hpp"
#include "control/ground_in_frame.hpp"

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

  // The sensors of the vehicle: they measure the active terrain and surface, from its `odom` at `odom_on_ground`. Empty
  // when sensing is off.
  auto sensing_of(const AppSettings& settings, const std::shared_ptr<const control::FrameTransform>& odom_on_ground)
    -> std::optional<control::GroundSensing>
  {
    const auto& sensing = settings.costmap.sensing;
    if (not senses_ground(settings)) { return std::nullopt; }
    control::GroundSensing ground{ .sensor = {}, .range = sensing.range };
    const auto from_odom = [&](costmap::GroundSource source) -> costmap::GroundSource {
      return [source = std::move(source), odom_on_ground](double x, double y) {
        return control::sample_in_frame(source, *odom_on_ground, { .x = x, .y = y });
      };
    };
    ground.sensor.set_source("terrain",
      from_odom(
        control::terrain_source(active_terrain(settings), sensing.confidence.value_or(terrain_confidence(settings)))));
    ground.sensor.set_source("surface",
      from_odom(control::surface_source(active_surface(settings),
        sensing.confidence.value_or(confidence_of(settings.surfaces, settings.surface)))));
    return ground;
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
    .local_size = settings.costmap.local_size,
    .learned = settings.costmap.learned.map };
  if (settings.terrain_aware_prediction) {
    world.ground["terrain"] = control::terrain_source(active_terrain(settings), terrain_confidence(settings));
    world.ground["surface"] = control::surface_source(
      mapped_surface(settings), confidence_of(settings.surfaces, mapped_surface_name(settings)));
  }
  return world;
}

auto local_map_of(const AppSettings& settings,
  costmap::Point place,
  std::shared_ptr<const control::FrameTransform> odom_on_ground) -> std::optional<control::LocalMap>
{
  if (not settings.terrain_aware_prediction) { return std::nullopt; }
  const auto& map = settings.costmap.planner;
  const auto own = with_active_setup(settings, [](const auto& setup) { return setup.local_map; });
  return control::LocalMap{ sensing_of(settings, odom_on_ground),
    active_speed_profile(settings),
    active_footprint(settings),
    { .size = own.size.value_or(settings.costmap.local_size),
      .resolution = own.resolution.value_or(map.resolution),
      .costmap = map.params,
      .ground = map.ground,
      .learned = settings.costmap.learned.map },
    place };
}

}// namespace app
