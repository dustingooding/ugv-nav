#include "app/planner_map.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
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

  // The ground map of the active terrain and the mapped surface (see mapped_surface), with the confidence of their
  // presets.
  auto planner_ground_of(const AppSettings& settings) -> std::shared_ptr<costmap::GroundMap>
  {
    auto ground = std::make_shared<costmap::GroundMap>();
    ground->set_source(
      "terrain", control::terrain_source(active_terrain(settings), confidence_of(settings.terrains, settings.terrain)));
    ground->set_source("surface",
      control::surface_source(mapped_surface(settings), confidence_of(settings.surfaces, mapped_surface_name(settings))));
    return ground;
  }

  // The ground that the vehicle senses near it: the active terrain and surface, with the confidence of their presets or
  // `confidence`.
  auto sensed_ground_of(const AppSettings& settings, std::optional<double> confidence) -> std::shared_ptr<costmap::GroundMap>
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
      const auto profile = simulation_config(settings, setup).speed_profile;
      if (profile.ground) { built->set_layer("ground", control::ground_cost_layer(ground, profile, area.ground)); }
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

  // [m] How far the outline at a pose that search checks can be from the outline that the vehicle has: the pose is
  // within half a cell diagonal and half a heading bin (2.5 degrees) of it, and a cell is allowed or not by its center.
  auto search_slack(const costmap::Costmap& map) -> double
  {
    constexpr double half_heading_bin = 2.5 * std::numbers::pi / 180.0;
    return std::numbers::sqrt2 * map.geometry().resolution + half_heading_bin * map.footprint().circumscribed_radius();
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
  std::vector<costmap::Zone> zones,
  const CostmapSettings& settings)
  : ground_{ std::move(ground) }, costmap_{ std::move(costmap) }, search_costmap_{ std::move(search_costmap) },
    zones_{ std::move(zones) }, zone_margin_{ settings.zone_margin }, search_{ settings.search },
    sensed_lethal_{ std::make_shared<std::vector<bool>>(costmap_->geometry().cell_count(), false) },
    learned_{ std::make_shared<costmap::LearnedGround>(costmap_->geometry(), costmap_->footprint(), settings.learned.map) }
{
  ground_->set_source("learned", costmap::learned_source(learned_));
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
  auto zones = active_zones(settings);
  if (not settings.terrain_aware_prediction and zones.empty()) { return std::nullopt; }
  const auto& area = settings.costmap;
  const auto geometry =
    costmap::GridGeometry::covering({ .x = area.min_x, .y = area.min_y }, { .x = area.max_x, .y = area.max_y }, area.resolution);
  auto ground = planner_ground_of(settings);
  auto costmap = costmap_over(settings, geometry, ground);
  auto search_settings = settings;
  search_settings.costmap.params.lethal_confidence = 0.0;
  auto search_costmap = costmap_over(search_settings, geometry, ground);
  if (not zones.empty()) {
    const double reach = area.zone_margin + search_slack(*search_costmap);
    search_costmap->set_floor("zones", [zones, reach](costmap::Point center) -> double {
      return costmap::clearance(zones, center) < reach ? costmap::inscribed : costmap::free_space;
    });
    search_costmap->rebuild();
  }
  return PlannerMap{ std::move(ground), std::move(costmap), std::move(search_costmap), std::move(zones), area };
}

auto lethal_cells(const costmap::Costmap& map) -> std::vector<costmap::Point>
{
  const auto& geometry = map.geometry();
  std::vector<costmap::Point> cells;
  for (int row = 0; row < geometry.rows; ++row) {
    for (int column = 0; column < geometry.columns; ++column) {
      const auto center = geometry.center({ .column = column, .row = row });
      const auto cost = map.at(center.x, center.y);
      if (cost and cost->value >= costmap::lethal) { cells.push_back(center); }
    }
  }
  return cells;
}

void PlannerMap::add_sensed(const std::vector<costmap::Point>& lethal_cells)
{
  if (lethal_cells.empty()) { return; }
  const auto& geometry = costmap_->geometry();
  auto lower_left = lethal_cells.front();
  auto upper_right = lethal_cells.front();
  for (const auto& center : lethal_cells) {
    const auto cell = geometry.cell_at(center.x, center.y);
    if (cell) { (*sensed_lethal_)[geometry.index(*cell)] = true; }
    lower_left = { .x = std::min(lower_left.x, center.x), .y = std::min(lower_left.y, center.y) };
    upper_right = { .x = std::max(upper_right.x, center.x), .y = std::max(upper_right.y, center.y) };
  }
  costmap_->rebuild(lower_left, upper_right);
  search_costmap_->rebuild(lower_left, upper_right);
}

auto PlannerMap::ground_snapshot() const -> std::shared_ptr<const costmap::GroundMap>
{
  auto snapshot = std::make_shared<costmap::GroundMap>(*ground_);
  snapshot->set_source("learned", costmap::learned_source(std::make_shared<const costmap::LearnedGround>(*learned_)));
  return snapshot;
}

auto PlannerMap::add_readings(const std::vector<costmap::GroundReading>& readings) -> bool
{
  std::optional<costmap::Area> changed;
  for (const auto& reading : readings) {
    const auto area = learned_->add(reading, *ground_);
    if (area) { changed = changed ? costmap::join(*changed, *area) : *area; }
  }
  if (not changed) { return false; }
  costmap_->rebuild(changed->lower_left, changed->upper_right);
  search_costmap_->rebuild(changed->lower_left, changed->upper_right);
  return true;
}

auto local_costmap_of(const AppSettings& settings, costmap::Point center) -> std::shared_ptr<costmap::Costmap>
{
  if (not settings.terrain_aware_prediction) { return nullptr; }
  const auto& area = settings.costmap;
  const double half = 0.5 * area.local_size;
  const auto geometry = costmap::GridGeometry::covering(
    { .x = center.x - half, .y = center.y - half }, { .x = center.x + half, .y = center.y + half }, area.resolution);
  return costmap_over(settings, geometry, sensed_ground_of(settings, settings.costmap.local_confidence));
}

auto PlannerMap::judge(const control::Path& path) const -> MapVerdict
{
  const auto poses = poses_along(path, costmap_->geometry().resolution);
  MapVerdict verdict{ .cost = costmap_->path_cost(poses), .impasse = std::nullopt };
  const auto impasse_at = [&](double distance, control::ImpasseKind kind) {
    return control::Impasse{ .distance = path.sample(distance).distance, .grade = 0.0, .kind = kind };
  };
  const auto& lethal = verdict.cost.first_lethal;
  const auto zone = costmap::check_path(zones_, costmap_->footprint(), poses, zone_margin_).entry;
  if (zone and (not lethal or zone->distance <= *lethal)) {
    verdict.impasse = impasse_at(zone->distance,
      zone->kind == costmap::ZoneKind::keep_out ? control::ImpasseKind::keep_out : control::ImpasseKind::keep_in);
  } else if (lethal) {
    verdict.impasse = impasse_at(*lethal, control::ImpasseKind::lethal_ground);
  }
  return verdict;
}

auto PlannerMap::forbidden_from(const costmap::Pose& start) const -> std::function<bool(const costmap::Pose&)>
{
  const auto& footprint = costmap_->footprint();
  if (zones_.empty() or costmap::broken_zone(zones_, footprint, start)) { return {}; }
  return [zones = zones_, footprint](const costmap::Pose& pose) {
    return costmap::broken_zone(zones, footprint, pose).has_value();
  };
}

}// namespace app
