#include "app/planner_map.hpp"

#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

#include "control/ground_costmap.hpp"

namespace app {

namespace {
  template<typename Presets> auto confidence_of(const Presets& presets, const std::string& name) -> double
  {
    const auto found = std::ranges::find(presets, name, &std::ranges::range_value_t<Presets>::name);
    return found == presets.end() ? 0.0 : found->confidence;
  }

  auto ground_map_of(const AppSettings& settings) -> std::shared_ptr<costmap::GroundMap>
  {
    auto ground = std::make_shared<costmap::GroundMap>();
    ground->set_source(
      "terrain", control::terrain_source(active_terrain(settings), confidence_of(settings.terrains, settings.terrain)));
    ground->set_source(
      "surface", control::surface_source(active_surface(settings), confidence_of(settings.surfaces, settings.surface)));
    return ground;
  }

  // The poses of base_link along `path`, about half a cell apart.
  auto poses_along(const control::Path& path, double resolution) -> std::vector<costmap::Pose>
  {
    const auto points = path.points();
    const auto stride = std::max<std::size_t>(1, static_cast<std::size_t>(std::lround(0.5 * resolution / path.spacing())));
    std::vector<costmap::Pose> poses;
    for (std::size_t i = 0; i < points.size(); i += stride) {
      poses.push_back({ .x = points[i].x, .y = points[i].y, .yaw = points[i].yaw });
    }
    if ((points.size() - 1) % stride != 0) {
      poses.push_back({ .x = points.back().x, .y = points.back().y, .yaw = points.back().yaw });
    }
    return poses;
  }
}// namespace

auto first_impasse(const std::optional<control::Impasse>& course, const std::optional<MapVerdict>& map)
  -> std::optional<control::Impasse>
{
  const auto& lethal = map ? map->impasse : std::nullopt;
  if (not lethal) { return course; }
  if (not course or lethal->distance < course->distance) { return lethal; }
  return course;
}

PlannerMap::PlannerMap(std::shared_ptr<costmap::GroundMap> ground, std::shared_ptr<costmap::Costmap> costmap)
  : ground_{ std::move(ground) }, costmap_{ std::move(costmap) }
{}

auto PlannerMap::build(const AppSettings& settings) -> std::optional<PlannerMap>
{
  if (not settings.terrain_aware_prediction) { return std::nullopt; }
  const auto& area = settings.costmap;
  const auto geometry =
    costmap::GridGeometry::covering({ .x = area.min_x, .y = area.min_y }, { .x = area.max_x, .y = area.max_y }, area.resolution);
  auto ground = ground_map_of(settings);
  auto costmap = with_active_setup(settings, [&](const auto& setup) {
    auto built = std::make_shared<costmap::Costmap>(geometry, area.params, control::footprint_of(setup.plant.chassis));
    built->set_layer(
      "ground", control::ground_cost_layer(ground, simulation_config(settings, setup).speed_profile, area.ground));
    return built;
  });
  costmap->rebuild();
  return PlannerMap{ std::move(ground), std::move(costmap) };
}

auto PlannerMap::judge(const control::Path& path) const -> MapVerdict
{
  const auto poses = poses_along(path, costmap_->geometry().resolution);
  MapVerdict verdict{ .cost = costmap_->path_cost(poses), .impasse = std::nullopt };
  if (verdict.cost.first_lethal) {
    const auto place = path.sample(*verdict.cost.first_lethal);
    verdict.impasse = control::Impasse{ .distance = place.distance,
      .grade = 0.0,
      .kind = control::ImpasseKind::lethal_ground };
  }
  return verdict;
}

}// namespace app
