#pragma once

#include <functional>
#include <memory>
#include <optional>
#include <unordered_set>
#include <vector>

#include "control/frame_transform.hpp"
#include "control/path.hpp"
#include "control/speed_profile.hpp"
#include "costmap/costmap.hpp"
#include "costmap/ground_map.hpp"
#include "costmap/ground_snapshot.hpp"
#include "costmap/learned_ground.hpp"
#include "costmap/zones.hpp"
#include "planning/map_area.hpp"
#include "planning/planner_world.hpp"

namespace planning {

// The planner's verdict on a path from its traversability map.
struct MapVerdict
{
  costmap::PathCost cost;// under the footprint along the path
  std::optional<control::Impasse> impasse;// the first of the lethal ground under the footprint and the zone that it breaks
};

// The first of the impasse on a course and the impasse in the map's verdict on it.
auto first_impasse(const std::optional<control::Impasse>& course, const std::optional<MapVerdict>& map)
  -> std::optional<control::Impasse>;

// The centers, in `map`, of the lethal cells of the guidance's local map, whose frame `odom` lies at `odom_to_map`.
auto lethal_cells(const costmap::Costmap& local, const control::FrameTransform& odom_to_map)
  -> std::vector<costmap::Point>;

// The planner's traversability map for one vehicle at one site (see PlannerWorld): the ground map (the sources of the
// world, and what the vehicle learned) and a costmap over the area of the map settings, with the vehicle's ground cost
// layer and footprint. Beside the costmap, the map holds the active zones: judge() checks them against the
// outline itself, also beyond the area of the costmap. The planner keeps the outline zone_margin from their edges.
class PlannerMap
{
public:
  // Empty when there is nothing to judge a route on: no ground source and no zones. With zones
  // but no ground source, all ground is unknown.
  // Without `area`, the map covers the area of the map settings.
  static auto build(const PlannerWorld& world, const std::optional<MapArea>& area = std::nullopt)
    -> std::optional<PlannerMap>;

  // This map over a wider area that covers `legs` (see wider_area). Empty when this map covers them. The two maps
  // share the ground and what the vehicle learned and sensed, so only one of them can stay in use.
  [[nodiscard]] auto widened_for(const std::vector<Leg>& legs) const -> std::optional<PlannerMap>;
  // This map over `area`, as widened_for.
  [[nodiscard]] auto over(const MapArea& area) const -> PlannerMap;
  [[nodiscard]] auto area() const -> const MapArea& { return area_; }

  // The verdict on the rest of `path` from `start_distance` [m]: to the end of an open path, one lap of a closed path.
  // Ground that the map calls lethal blocks the path where the outline covers it, whatever its confidence.
  // A path that starts in a zone may leave it, but not come back (see costmap::check_path).
  [[nodiscard]] auto judge(const control::Path& path, double start_distance = 0.0) const -> MapVerdict;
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
  // What this map knows of the ground in a square of side `size` [m] around `place`, without the readings of this drive:
  // for the local map of the vehicle.
  [[nodiscard]] auto ground_around(costmap::Point place, double size) const -> costmap::GroundSnapshot;
  // [m] The side of the vehicle's local map.
  [[nodiscard]] auto local_size() const -> double { return local_size_; }
  [[nodiscard]] auto learned() const -> const costmap::LearnedGround& { return *learned_; }
  [[nodiscard]] auto search() const -> const RouteSearchSettings& { return search_; }

private:
  PlannerMap(std::shared_ptr<costmap::GroundMap> ground,
    costmap::CostLayer ground_layer,
    std::shared_ptr<costmap::Costmap> costmap,
    std::shared_ptr<costmap::Costmap> search_costmap,
    const PlannerWorld& world,
    MapArea area);

  std::shared_ptr<costmap::GroundMap> ground_;
  costmap::CostLayer ground_layer_;// the cost of `ground_` for the vehicle, a layer of both costmaps
  std::shared_ptr<costmap::Costmap> costmap_;
  std::shared_ptr<costmap::Costmap> search_costmap_;
  std::vector<costmap::Zone> zones_;
  double zone_margin_;// [m]
  MapArea area_;
  costmap::GridGeometry home_;// the area of the map settings
  MapAreaParams growth_;
  RouteSearchSettings search_;
  // The vehicle can sense and learn past the area of the costmap, so both are on the lattice of its cells as far as a
  // route can go. They hold only the cells that the vehicle knows.
  costmap::GridGeometry lattice_;
  std::shared_ptr<std::unordered_set<std::size_t>> sensed_lethal_;// the indices of the cells
  std::shared_ptr<costmap::LearnedGround> learned_;// a source of ground_
  costmap::GroundSource earlier_drives_;// a source of ground_, or empty
  double local_size_;// [m]
};

}// namespace planning
