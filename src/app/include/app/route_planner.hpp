#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "app/planner_map.hpp"
#include "app/route_gate.hpp"
#include "control/reference.hpp"

namespace app {

// Why the control side asks the planner for a route.
enum class PlanReason {
  operator_route,// the operator sent a route
  lethal_block,// the guidance found lethal ground on its course
  hold// the vehicle holds at an impasse, or a zone blocks its course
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

// The planner: judges a route on its traversability map, and searches a way around what the vehicle cannot pass (see
// shape_route). It knows the vehicle only from the requests.
// - A route of the operator always gets a preview, traversable or not.
// - After a lethal block, the planner puts the sensed ground on its map and proposes the rest of the route.
// - After a hold, it proposes the rest of the route only when search changed a leg and the route is traversable,
//   because the same route holds the vehicle again.
class RoutePlanner
{
public:
  // The map that the planner judges each route on. Empty: it judges routes without one, and proposes none itself.
  void set_map(std::optional<PlannerMap> map) { map_ = std::move(map); }
  [[nodiscard]] auto map() const -> const std::optional<PlannerMap>& { return map_; }

  // Puts ground that the vehicle sensed onto the map.
  void add_sensed(const std::vector<costmap::Point>& lethal_cells);
  // Answers `request` on the map as it is. When `cancelled` becomes true, the answer comes at once and is of no use.
  [[nodiscard]] auto plan(PlanRequest request, const std::function<bool()>& cancelled = {}) const -> PlanResult;

private:
  [[nodiscard]] auto preview(const PlanRequest& request, const std::function<bool()>& cancelled) const -> RoutePreview;

  std::optional<PlannerMap> map_;
};

}// namespace app
