#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "planning/planner_map.hpp"
#include "planning/route_gate.hpp"
#include "control/guidance_runner.hpp"
#include "control/reference.hpp"

namespace planning {

// Why the control side asks the planner for a route.
enum class PlanReason {
  operator_route,// the operator sent a route
  lethal_block,// the guidance found lethal ground on its course
  hold,// the vehicle holds at an impasse, or a zone blocks its course
  zone_breach// the vehicle stands in a keep-out zone or outside the keep-in zones
};

// What the control side of a vehicle tells the planner when it asks for a route. It is a message: plain data that the
// planner can read in another thread or process while the vehicle drives on.
struct PlanRequest
{
  std::uint64_t id{};// the answer has the same id
  PlanReason reason{ PlanReason::operator_route };
  RouteRequest route;// the route as sent, or the rest of the route that the vehicle drives
  std::vector<control::Waypoint> drawn;// the course to judge, before search
  control::PathClosure closure{ control::PathClosure::open };// of the course to judge
  std::size_t appended_from{};// of an append: the index of its first waypoint in `drawn`
  control::SpeedProfileParams profile;
  control::VehicleState vehicle;// as the vehicle measured it
  int vehicle_route{};// the route that the vehicle drove (GuidanceStatus::route)
  control::LearnedGround learned;
  std::vector<costmap::Point> sensed_lethal;// the lethal cells that the vehicle sensed, for the planner's map
};

// The planner's answer to a request.
struct PlanResult
{
  PlanRequest request;
  std::optional<RoutePreview> preview;// empty when the planner has no route to propose
  std::string error;// why the planner failed, when it did
};

// What the control side tells the planner when it asks whether the vehicle can make the rest of its route, after the
// guidance reported evidence that it cannot. A message, as PlanRequest is.
struct VerdictRequest
{
  std::uint64_t id{};// the answer has the same id
  std::vector<control::Waypoint> waypoints;// of the course that the vehicle drives
  control::PathClosure closure{ control::PathClosure::open };
  control::SpeedProfileParams profile;
  control::ImpasseReport report;
};

// The planner's verdict on the rest of the route.
struct RouteVerdict
{
  VerdictRequest request;
  std::optional<control::Impasse> impasse;// where the vehicle stops on the rest of the route, when it does
  std::string error;// why the planner could not judge the route, when it could not

  [[nodiscard]] auto judged() const -> bool { return error.empty(); }
};

// The planner: judges a route on its traversability map, and searches a way around what the vehicle cannot pass (see
// shape_route). It knows the vehicle only from the requests.
// - A route of the operator always gets a preview, traversable or not.
// - After a lethal block, the planner puts the sensed ground on its map and proposes the rest of the route.
// - After a hold, it proposes the rest of the route only when search changed a leg and the route is traversable,
//   because the same route holds the vehicle again.
// - In a zone breach, it proposes the cheapest way to ground that is clear of the zones. The way ends there.
class RoutePlanner
{
public:
  // The map that the planner judges each route on. Empty: it judges routes without one, and proposes none itself.
  void set_map(std::optional<PlannerMap> map);
  // A map of the same place with other zones or with the elevation of more ground. The ground that the vehicle sensed
  // and learned goes onto it too, and it covers the area of the map before.
  void change_zones(std::optional<PlannerMap> map);
  [[nodiscard]] auto map() const -> const std::optional<PlannerMap>& { return map_; }

  // The map over an area that covers the course of `request`, or the place `vehicle`. Empty when the map covers it.
  [[nodiscard]] auto widened_for(const PlanRequest& request) const -> std::optional<PlannerMap>;
  [[nodiscard]] auto widened_for(costmap::Point vehicle) const -> std::optional<PlannerMap>;
  // Takes the widened map in the place of the one that it comes from.
  void widen(PlannerMap map) { map_ = std::move(map); }

  // Puts ground that the vehicle sensed onto the map.
  void add_sensed(const std::vector<costmap::Point>& lethal_cells);
  // Puts what the vehicle measured of the ground onto the map. False when the map did not change.
  auto add_readings(const std::vector<costmap::GroundReading>& readings) -> bool;
  // The ground around `vehicle` for its local map, when the vehicle needs it: it has none from this map, or it is more
  // than snapshot_spacing from the middle of the last one. Null when it needs none. A message to the control side.
  [[nodiscard]] auto ground_due(costmap::Point vehicle) -> std::shared_ptr<const costmap::GroundSnapshot>;
  // Answers `request` on the map as it is. When `cancelled` becomes true, the answer comes at once and is of no use.
  [[nodiscard]] auto plan(PlanRequest request, const std::function<bool()>& cancelled = {}) const -> PlanResult;
  // Judges the rest of a route from the progress in the report, within the grip and with the resistance in its
  // evidence. The verdict names the first of the impasse on the ground, the impasse on the map, and the block that the
  // guidance reported. The planner judges only when it knows the ground or something blocks the vehicle.
  [[nodiscard]] auto judge(VerdictRequest request) const -> RouteVerdict;

private:
  static constexpr double snapshot_spacing = 50.0;// [m]
  // [m] How far a snapshot reaches past the local map of a vehicle at the snapshot spacing, on each side.
  static constexpr double snapshot_spare = 20.0;

  [[nodiscard]] auto on_map_ground(control::SpeedProfileParams profile) const -> control::SpeedProfileParams;
  [[nodiscard]] auto first_impasse_ahead(const VerdictRequest& request) const -> std::optional<control::Impasse>;
  [[nodiscard]] auto preview(const PlanRequest& request, const std::function<bool()>& cancelled) const -> RoutePreview;

  [[nodiscard]] auto way_out(const PlanRequest& request, const std::function<bool()>& cancelled) const
    -> std::optional<RoutePreview>;

  std::optional<PlannerMap> map_;
  std::vector<costmap::Point> sensed_;// the lethal cells on the map that the vehicle sensed
  std::vector<costmap::GroundReading> readings_;// what the vehicle measured of the ground
  std::optional<costmap::Point> sent_around_;// the middle of the last ground snapshot of this map
};

}// namespace planning
