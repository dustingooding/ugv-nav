#pragma once

#include <optional>
#include <utility>

#include "app/route_planner.hpp"
#include "app/route_supervisor.hpp"

namespace app {

// A route supervisor and a planner in one thread: the planner answers each request at once. Headless runs use it, so
// that a run gives the same result each time. The visualizer has the planner in its own thread (see PlannerThread).
class Supervisor
{
public:
  explicit Supervisor(bool auto_approve) : routes_{ auto_approve } {}

  // Sends a route of the operator. True when the vehicle took it at once (auto-approve). Otherwise it waits for
  // approval. Throws std::invalid_argument for a route that makes no course.
  template<typename Simulation> auto send(Simulation& simulation, RouteRequest route) -> bool
  {
    return answer(simulation, routes_.request(simulation, std::move(route))) == Taken::applied;
  }

  // Sends the rest of the route again after a block or a hold at an impasse, and gives the vehicle an accepted way
  // around at the place where it starts. Call it after each step. True when it sent a route.
  template<typename Simulation> auto replan(Simulation& simulation) -> bool
  {
    (void)routes_.advance(simulation);
    auto request = routes_.replan_request(simulation);
    return request and answer(simulation, std::move(*request)) != Taken::dropped;
  }

  template<typename Simulation> auto approve(Simulation& simulation) -> bool { return routes_.approve(simulation); }
  auto reject() -> std::optional<RouteRequest> { return routes_.reject(); }
  void set_auto_approve(bool auto_approve) { routes_.set_auto_approve(auto_approve); }
  void set_map(std::optional<PlannerMap> map) { planner_.set_map(std::move(map)); }
  // Plans on `map`, which has other zones, and plans the pending route again. Call it after the guidance has the zones.
  template<typename Simulation> void change_zones(Simulation& simulation, std::optional<PlannerMap> map)
  {
    planner_.change_zones(std::move(map));
    if (auto request = routes_.zones_changed(simulation)) { (void)answer(simulation, std::move(*request)); }
  }

  [[nodiscard]] auto replans() const -> int { return routes_.replans(); }
  [[nodiscard]] auto gate() const -> const RouteGate& { return routes_.gate(); }
  [[nodiscard]] auto last_preview() const -> const std::optional<RoutePreview>& { return routes_.last_preview(); }

private:
  template<typename Simulation> auto answer(Simulation& simulation, PlanRequest request) -> Taken
  {
    planner_.add_sensed(request.sensed_lethal);
    return routes_.take(simulation, planner_.plan(std::move(request)));
  }

  RouteSupervisor routes_;
  RoutePlanner planner_;
};

}// namespace app
