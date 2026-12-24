#include "app/planner_map.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <thread>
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

  // The threads that build a planner's map: half of the cores, so that the control side keeps its own.
  auto map_workers() -> int { return std::clamp(static_cast<int>(std::thread::hardware_concurrency()) / 2, 1, 8); }

  auto home_of(const CostmapSettings& area) -> costmap::GridGeometry
  {
    return costmap::GridGeometry::covering(
      { .x = area.min_x, .y = area.min_y }, { .x = area.max_x, .y = area.max_y }, area.resolution);
  }

  // The cells of `home` and the cells around it, out to 1000 km. A cell takes memory only when something is known of it.
  auto lattice_around(const costmap::GridGeometry& home) -> costmap::GridGeometry
  {
    constexpr double range = 1.0e6;// [m]
    const int reach = static_cast<int>(std::ceil(range / home.resolution));
    auto lattice = home;
    lattice.origin_x -= reach * home.resolution;
    lattice.origin_y -= reach * home.resolution;
    lattice.columns += 2 * reach;
    lattice.rows += 2 * reach;
    return lattice;
  }

  // The ground cost layer of the active vehicle on `ground`. Empty when its speed profile knows no ground.
  auto ground_layer_of(const AppSettings& settings, const std::shared_ptr<costmap::GroundMap>& ground)
    -> costmap::CostLayer
  {
    return with_active_setup(settings, [&](const auto& setup) -> costmap::CostLayer {
      const auto profile = simulation_config(settings, setup).speed_profile;
      if (not profile.ground) { return {}; }
      return control::ground_cost_layer(ground, profile, settings.costmap.ground);
    });
  }

  // Moves two costmaps of the same cells to `area`. Their ground cost is the same and is most of the work, so the first
  // keeps it for the second.
  void cover_both(costmap::Costmap& first,
    costmap::Costmap& second,
    const costmap::CostLayer& ground,
    const MapArea& area)
  {
    if (not ground) {
      first.cover(area.geometry, area.holds, map_workers());
      second.cover(area.geometry, area.holds, map_workers());
      return;
    }
    costmap::TileGrid<costmap::Estimate> known{ area.geometry, {}, area.holds };
    const auto cell_at = [&](costmap::Point center) { return *area.geometry.cell_at(center.x, center.y); };
    first.set_layer("ground", [&](costmap::Point center) { return known[cell_at(center)] = ground(center); });
    second.set_layer("ground", [&](costmap::Point center) { return known[cell_at(center)]; });
    first.cover(area.geometry, area.holds, map_workers());
    second.cover(area.geometry, area.holds, map_workers());
    first.set_layer("ground", ground);
    second.set_layer("ground", ground);
  }

  // A costmap over `geometry` with the active vehicle's footprint and its ground cost layer on `ground`, not built.
  auto costmap_over(const AppSettings& settings,
    const costmap::GridGeometry& geometry,
    const std::shared_ptr<costmap::GroundMap>& ground) -> std::shared_ptr<costmap::Costmap>
  {
    const auto& area = settings.costmap;
    auto costmap = with_active_setup(settings, [&](const auto& setup) {
      auto built = std::make_shared<costmap::Costmap>(geometry, area.params, control::footprint_of(setup.plant.chassis));
      return built;
    });
    if (auto layer = ground_layer_of(settings, ground)) { costmap->set_layer("ground", std::move(layer)); }
    return costmap;
  }

  // The poses of base_link along `path` from `start_distance` [m], about half a cell apart: to the end of an open path,
  // one lap of a closed path.
  auto poses_along(const control::Path& path, double start_distance, double resolution) -> std::vector<costmap::Pose>
  {
    const auto points = path.points();
    const auto stride = std::max<std::size_t>(1, static_cast<std::size_t>(std::lround(0.5 * resolution / path.spacing())));
    const auto last = points.size() - 1;// on a closed path: the first sample again
    const auto start =
      std::min(static_cast<std::size_t>(std::lround(path.normalize_distance(start_distance) / path.spacing())), last);
    const auto count = path.is_closed() ? last : last - start;
    std::vector<costmap::Pose> poses;
    const auto add = [&](std::size_t step) {
      const auto index = start + step;
      const auto& point = points[index > last ? index - last : index];
      poses.push_back({ .x = point.x, .y = point.y, .yaw = point.yaw });
    };
    for (std::size_t step = 0; step <= count; step += stride) { add(step); }
    if (count % stride != 0) { add(count); }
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
  costmap::CostLayer ground_layer,
  std::shared_ptr<costmap::Costmap> costmap,
  std::shared_ptr<costmap::Costmap> search_costmap,
  std::vector<costmap::Zone> zones,
  const CostmapSettings& settings,
  MapArea area)
  : ground_{ std::move(ground) }, ground_layer_{ std::move(ground_layer) },
    costmap_{ std::move(costmap) }, search_costmap_{ std::move(search_costmap) },
    zones_{ std::move(zones) }, zone_margin_{ settings.zone_margin }, area_{ std::move(area) },
    home_{ home_of(settings) }, growth_{ settings.growth }, search_{ settings.search },
    lattice_{ lattice_around(home_) },
    sensed_lethal_{ std::make_shared<std::unordered_set<std::size_t>>() },
    learned_{ std::make_shared<costmap::LearnedGround>(lattice_, costmap_->footprint(), settings.learned.map) }
{
  ground_->set_source("learned", costmap::learned_source(learned_));
  const auto sensed_layer = [lattice = lattice_, sensed = sensed_lethal_](costmap::Point center) {
    const auto cell = lattice.cell_at(center.x, center.y);
    const bool lethal = cell and sensed->contains(lattice.index(*cell));
    return lethal ? costmap::Estimate{ .value = costmap::lethal, .confidence = 1.0 } : costmap::Estimate{};
  };
  costmap_->set_layer("sensed", sensed_layer);
  search_costmap_->set_layer("sensed", sensed_layer);
}

auto PlannerMap::build(const AppSettings& settings, const std::optional<MapArea>& area) -> std::optional<PlannerMap>
{
  auto zones = active_zones(settings);
  if (not settings.terrain_aware_prediction and zones.empty()) { return std::nullopt; }
  auto over = area.value_or(MapArea{ .geometry = home_of(settings.costmap), .holds = {} });
  auto ground = planner_ground_of(settings);
  // Each costmap samples its layers once, when it has all of them, and only in the area that it holds.
  const costmap::GridGeometry no_cells{ .origin_x = over.geometry.origin_x,
    .origin_y = over.geometry.origin_y,
    .resolution = over.geometry.resolution,
    .columns = 0,
    .rows = 0 };
  auto costmap = costmap_over(settings, no_cells, ground);
  auto search_settings = settings;
  search_settings.costmap.params.lethal_confidence = 0.0;
  auto search_costmap = costmap_over(search_settings, no_cells, ground);
  if (not zones.empty()) {
    const double reach = settings.costmap.zone_margin + search_slack(*search_costmap);
    search_costmap->set_floor("zones", [zones, reach](costmap::Point center) -> double {
      return costmap::clearance(zones, center) < reach ? costmap::inscribed : costmap::free_space;
    });
  }
  auto ground_layer = ground_layer_of(settings, ground);
  cover_both(*costmap, *search_costmap, ground_layer, over);
  return PlannerMap{ std::move(ground),
    std::move(ground_layer),
    std::move(costmap),
    std::move(search_costmap),
    std::move(zones),
    settings.costmap,
    std::move(over) };
}

auto PlannerMap::widened_for(const std::vector<Leg>& legs) const -> std::optional<PlannerMap>
{
  const auto covers = [&](costmap::Point point) {
    const auto cell = costmap_->geometry().cell_at(point.x, point.y);
    return cell and costmap_->holds(*cell);
  };
  const auto wider = wider_area(area_, covers, home_, legs, growth_);
  return wider ? std::optional{ over(*wider) } : std::nullopt;
}

auto PlannerMap::over(const MapArea& area) const -> PlannerMap
{
  auto map = *this;
  map.area_ = area;
  map.costmap_ = std::make_shared<costmap::Costmap>(*costmap_);
  map.search_costmap_ = std::make_shared<costmap::Costmap>(*search_costmap_);
  cover_both(*map.costmap_, *map.search_costmap_, ground_layer_, area);
  return map;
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
  auto lower_left = lethal_cells.front();
  auto upper_right = lethal_cells.front();
  for (const auto& center : lethal_cells) {
    if (const auto cell = lattice_.cell_at(center.x, center.y)) { sensed_lethal_->insert(lattice_.index(*cell)); }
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
  if (not changed or costmap_->geometry().cells_touching(changed->lower_left, changed->upper_right).empty()) {
    return false;
  }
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
  auto costmap = costmap_over(settings, geometry, sensed_ground_of(settings, settings.costmap.local_confidence));
  costmap->rebuild();
  return costmap;
}

auto PlannerMap::judge(const control::Path& path, double start_distance) const -> MapVerdict
{
  const auto poses = poses_along(path, start_distance, costmap_->geometry().resolution);
  MapVerdict verdict{ .cost = costmap_->path_cost(poses), .impasse = std::nullopt };
  const auto impasse_at = [&](double distance, control::ImpasseKind kind) {
    return control::Impasse{ .distance = path.sample(start_distance + distance).distance, .grade = 0.0, .kind = kind };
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
