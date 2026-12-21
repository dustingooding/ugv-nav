#pragma once

#include <memory>
#include <optional>

#include "app/app_settings.hpp"
#include "control/path.hpp"
#include "control/speed_profile.hpp"
#include "costmap/costmap.hpp"
#include "costmap/ground_map.hpp"

namespace app {

// The planner's verdict on a path from its traversability map.
struct MapVerdict
{
  costmap::PathCost cost;// under the footprint along the path
  std::optional<control::Impasse> impasse;// lethal_ground, where the footprint first covers a lethal cell
};

// The first of the impasse on a course and the lethal ground in the map's verdict on it.
auto first_impasse(const std::optional<control::Impasse>& course, const std::optional<MapVerdict>& map)
  -> std::optional<control::Impasse>;

// The planner's traversability map for the active vehicle on the session's ground: the ground map (terrain and surface,
// each with the confidence of its preset) and a costmap over the area of the costmap settings, with the vehicle's
// ground cost layer and footprint.
class PlannerMap
{
public:
  // Empty when the planner has no ground map (terrain-unaware prediction).
  static auto build(const AppSettings& settings) -> std::optional<PlannerMap>;

  [[nodiscard]] auto judge(const control::Path& path) const -> MapVerdict;
  // Puts the lethal cells of `local` (the guidance's local map) onto this map as sensed lethal ground, with confidence
  // 1. Sensed ground stays until the map is built again.
  void add_sensed(const costmap::Costmap& local);

  [[nodiscard]] auto costmap() const -> const costmap::Costmap& { return *costmap_; }
  // The map for route search. It has the layers of costmap(), but ground that the vehicle cannot pass on any heading is
  // lethal at any confidence. The drive check of a route (find_impasse) rejects that ground at any confidence too, so
  // a searched route passes it.
  [[nodiscard]] auto search_costmap() const -> const costmap::Costmap& { return *search_costmap_; }
  [[nodiscard]] auto ground() const -> const costmap::GroundMap& { return *ground_; }
  [[nodiscard]] auto search() const -> const RouteSearchSettings& { return search_; }

private:
  PlannerMap(std::shared_ptr<costmap::GroundMap> ground,
    std::shared_ptr<costmap::Costmap> costmap,
    std::shared_ptr<costmap::Costmap> search_costmap,
    RouteSearchSettings search);

  std::shared_ptr<costmap::GroundMap> ground_;
  std::shared_ptr<costmap::Costmap> costmap_;
  std::shared_ptr<costmap::Costmap> search_costmap_;
  RouteSearchSettings search_;
  std::shared_ptr<std::vector<bool>> sensed_lethal_;// one flag for each cell of the costmap
};

}// namespace app
