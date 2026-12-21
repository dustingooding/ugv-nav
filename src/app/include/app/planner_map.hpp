#pragma once

#include <functional>
#include <memory>
#include <optional>
#include <vector>

#include "app/app_settings.hpp"
#include "control/path.hpp"
#include "control/speed_profile.hpp"
#include "costmap/costmap.hpp"
#include "costmap/ground_map.hpp"
#include "costmap/learned_ground.hpp"
#include "costmap/zones.hpp"

namespace app {

// The planner's verdict on a path from its traversability map.
struct MapVerdict
{
  costmap::PathCost cost;// under the footprint along the path
  std::optional<control::Impasse> impasse;// the first of the lethal ground under the footprint and the zone that it breaks
};

// The first of the impasse on a course and the impasse in the map's verdict on it.
auto first_impasse(const std::optional<control::Impasse>& course, const std::optional<MapVerdict>& map)
  -> std::optional<control::Impasse>;

// The centers of the lethal cells of `map`, for example of the guidance's local map.
auto lethal_cells(const costmap::Costmap& map) -> std::vector<costmap::Point>;

// The planner's traversability map for the active vehicle on the session's ground: the ground map (terrain and surface,
// each with the confidence of its preset, and what the vehicle learned) and a costmap over the area of the costmap settings, with the vehicle's
// ground cost layer and footprint. Beside the costmap, the map holds the active zones: judge() checks them against the
// outline itself, also beyond the area of the costmap. The planner keeps the outline zone_margin from their edges.
class PlannerMap
{
public:
  // Empty when there is nothing to judge a route on: no ground map (terrain-unaware prediction) and no zones. With zones
  // but no ground map, all ground is unknown.
  static auto build(const AppSettings& settings) -> std::optional<PlannerMap>;

  // A path that starts in a zone may leave it, but not come back (see costmap::check_path).
  [[nodiscard]] auto judge(const control::Path& path) const -> MapVerdict;
  // The poses that a path from `start` may not have, whatever else it does: those in a zone, unless it starts in one.
  [[nodiscard]] auto forbidden_from(const costmap::Pose& start) const -> std::function<bool(const costmap::Pose&)>;
  // Puts the centers of lethal cells that the vehicle sensed (see lethal_cells) onto this map as lethal ground, with
  // confidence 1. Sensed ground stays until the map is built again.
  void add_sensed(const std::vector<costmap::Point>& lethal_cells);
  // Puts what the vehicle measured of the ground onto this map (see costmap::LearnedGround). It stays until the map is
  // built again. False when no cell changed.
  auto add_readings(const std::vector<costmap::GroundReading>& readings) -> bool;

  // The ground, without the zones.
  [[nodiscard]] auto costmap() const -> const costmap::Costmap& { return *costmap_; }
  // The map for route search. It has the layers of costmap(), but ground that the vehicle cannot pass on any heading is
  // lethal at any confidence. The drive check of a route (find_impasse) rejects that ground at any confidence too, so
  // a searched route passes it. The zones and their margin have the inscribed cost: a path may leave them, not enter.
  [[nodiscard]] auto search_costmap() const -> const costmap::Costmap& { return *search_costmap_; }
  [[nodiscard]] auto ground() const -> const costmap::GroundMap& { return *ground_; }
  // A copy of the ground that does not change when this map learns more: for a route verdict that another thread may
  // read later (see control::GroundCapability::ground_map).
  [[nodiscard]] auto ground_snapshot() const -> std::shared_ptr<const costmap::GroundMap>;
  [[nodiscard]] auto learned() const -> const costmap::LearnedGround& { return *learned_; }
  [[nodiscard]] auto search() const -> const RouteSearchSettings& { return search_; }

private:
  PlannerMap(std::shared_ptr<costmap::GroundMap> ground,
    std::shared_ptr<costmap::Costmap> costmap,
    std::shared_ptr<costmap::Costmap> search_costmap,
    std::vector<costmap::Zone> zones,
    const CostmapSettings& settings);

  std::shared_ptr<costmap::GroundMap> ground_;
  std::shared_ptr<costmap::Costmap> costmap_;
  std::shared_ptr<costmap::Costmap> search_costmap_;
  std::vector<costmap::Zone> zones_;
  double zone_margin_;// [m]
  RouteSearchSettings search_;
  std::shared_ptr<std::vector<bool>> sensed_lethal_;// one flag for each cell of the costmap
  std::shared_ptr<costmap::LearnedGround> learned_;// a source of ground_
};

}// namespace app
