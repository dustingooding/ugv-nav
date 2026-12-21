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

  // The ground map of the active terrain and surface, with the confidence of their presets or `confidence`.
  auto ground_map_of(const AppSettings& settings, std::optional<double> confidence = std::nullopt)
    -> std::shared_ptr<costmap::GroundMap>
  {
    auto ground = std::make_shared<costmap::GroundMap>();
    ground->set_source("terrain",
      control::terrain_source(
        active_terrain(settings), confidence.value_or(confidence_of(settings.terrains, settings.terrain))));
    ground->set_source("surface",
      control::surface_source(
        active_surface(settings), confidence.value_or(confidence_of(settings.surfaces, settings.surface))));
    return ground;
  }

  // A costmap over `geometry` with the active vehicle's footprint and its ground cost layer on `ground`, built.
  auto costmap_over(const AppSettings& settings,
    const costmap::GridGeometry& geometry,
    const std::shared_ptr<costmap::GroundMap>& ground) -> std::shared_ptr<costmap::Costmap>
  {
    const auto& area = settings.costmap;
    auto costmap = with_active_setup(settings, [&](const auto& setup) {
      auto built = std::make_shared<costmap::Costmap>(geometry, area.params, control::footprint_of(setup.plant.chassis));
      built->set_layer(
        "ground", control::ground_cost_layer(ground, simulation_config(settings, setup).speed_profile, area.ground));
      return built;
    });
    costmap->rebuild();
    return costmap;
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

PlannerMap::PlannerMap(std::shared_ptr<costmap::GroundMap> ground,
  std::shared_ptr<costmap::Costmap> costmap,
  std::shared_ptr<costmap::Costmap> search_costmap,
  RouteSearchSettings search)
  : ground_{ std::move(ground) }, costmap_{ std::move(costmap) }, search_costmap_{ std::move(search_costmap) },
    search_{ search },
    sensed_lethal_{ std::make_shared<std::vector<bool>>(costmap_->geometry().cell_count(), false) }
{
  const auto sensed_layer = [geometry = costmap_->geometry(), sensed = sensed_lethal_](costmap::Point center) {
    const auto cell = geometry.cell_at(center.x, center.y);
    const bool lethal = cell and (*sensed)[geometry.index(*cell)];
    return lethal ? costmap::Estimate{ .value = costmap::lethal, .confidence = 1.0 } : costmap::Estimate{};
  };
  costmap_->set_layer("sensed", sensed_layer);
  search_costmap_->set_layer("sensed", sensed_layer);
}

auto PlannerMap::build(const AppSettings& settings) -> std::optional<PlannerMap>
{
  if (not settings.terrain_aware_prediction) { return std::nullopt; }
  const auto& area = settings.costmap;
  const auto geometry =
    costmap::GridGeometry::covering({ .x = area.min_x, .y = area.min_y }, { .x = area.max_x, .y = area.max_y }, area.resolution);
  auto ground = ground_map_of(settings);
  auto costmap = costmap_over(settings, geometry, ground);
  auto search_settings = settings;
  search_settings.costmap.params.lethal_confidence = 0.0;
  auto search_costmap = costmap_over(search_settings, geometry, ground);
  return PlannerMap{ std::move(ground), std::move(costmap), std::move(search_costmap), settings.costmap.search };
}

void PlannerMap::add_sensed(const costmap::Costmap& local)
{
  const auto& from = local.geometry();
  const auto& to = costmap_->geometry();
  bool any = false;
  for (int row = 0; row < from.rows; ++row) {
    for (int column = 0; column < from.columns; ++column) {
      const auto center = from.center({ .column = column, .row = row });
      const auto cost = local.at(center.x, center.y);
      const auto cell = to.cell_at(center.x, center.y);
      if (not cost or cost->value < costmap::lethal or not cell) { continue; }
      (*sensed_lethal_)[to.index(*cell)] = true;
      any = true;
    }
  }
  if (not any) { return; }
  const costmap::Point lower_left{ .x = from.origin_x, .y = from.origin_y };
  const costmap::Point upper_right{ .x = from.origin_x + from.resolution * from.columns,
    .y = from.origin_y + from.resolution * from.rows };
  costmap_->rebuild(lower_left, upper_right);
  search_costmap_->rebuild(lower_left, upper_right);
}

auto local_costmap_of(const AppSettings& settings, costmap::Point center) -> std::shared_ptr<costmap::Costmap>
{
  if (not settings.terrain_aware_prediction) { return nullptr; }
  const auto& area = settings.costmap;
  const double half = 0.5 * area.local_size;
  const auto geometry = costmap::GridGeometry::covering(
    { .x = center.x - half, .y = center.y - half }, { .x = center.x + half, .y = center.y + half }, area.resolution);
  return costmap_over(settings, geometry, ground_map_of(settings, settings.costmap.local_confidence));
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
