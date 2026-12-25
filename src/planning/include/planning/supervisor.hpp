#pragma once

#include <optional>
#include <utility>

#include "planning/route_planner.hpp"
#include "planning/route_supervisor.hpp"

namespace planning {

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

  // Gets the planner's verdict on each impasse report of the guidance that has none.
  template<typename Simulation> void judge_reports(const Simulation& simulation)
  {
    while (auto request = routes_.verdict_request(simulation)) {
      routes_.take_verdict(planner_.judge(std::move(*request)));
    }
  }

  // Gives the vehicle the planner's ground around it, when it needs it (see RoutePlanner::ground_due).
  template<typename Simulation> void send_ground(Simulation& simulation)
  {
    const auto vehicle = simulation.measured_state();
    if (auto ground = planner_.ground_due({ .x = vehicle.x, .y = vehicle.y })) {
      simulation.set_ground_snapshot(std::move(ground));
    }
  }

  // Sends the rest of the route again after a block or a hold at an impasse, and gives the vehicle an accepted way
  // around at the place where it starts. Call it after each step. True when it sent a route.
  template<typename Simulation> auto replan(Simulation& simulation) -> bool
  {
    send_ground(simulation);
    judge_reports(simulation);
    (void)routes_.advance(simulation);
    learn(simulation);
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

  [[nodiscard]] auto verdicts() const -> const std::vector<RouteVerdict>& { return routes_.verdicts(); }
  [[nodiscard]] auto replans() const -> int { return routes_.replans(); }
  // The ground readings that went onto the planner's map.
  [[nodiscard]] auto readings_learned() const -> std::size_t { return readings_learned_; }
  [[nodiscard]] auto planner() const -> const RoutePlanner& { return planner_; }
  [[nodiscard]] auto gate() const -> const RouteGate& { return routes_.gate(); }
  [[nodiscard]] auto last_preview() const -> const std::optional<RoutePreview>& { return routes_.last_preview(); }

private:
  // Puts the ground readings of the vehicle onto the planner's map, at most once each learning_period of simulated time,
  // as the server sends them.
  template<typename Simulation> void learn(Simulation& simulation)
  {
    auto readings = simulation.take_ground_readings();
    unlearned_.insert(unlearned_.end(), readings.begin(), readings.end());
    const double time = simulation.time();
    if (time >= last_learned_ and time < last_learned_ + learning_period) { return; }
    last_learned_ = time;
    flush_readings();
  }

  void flush_readings()
  {
    if (unlearned_.empty()) { return; }
    planner_.add_readings(unlearned_);
    readings_learned_ += unlearned_.size();
    unlearned_.clear();
  }

  template<typename Simulation> auto answer(Simulation& simulation, PlanRequest request) -> Taken
  {
    flush_readings();
    planner_.add_sensed(request.sensed_lethal);
    if (auto wider = planner_.widened_for(request)) { planner_.widen(std::move(*wider)); }
    return routes_.take(simulation, planner_.plan(std::move(request)));
  }

  static constexpr double learning_period = 1.0;// [s]

  RouteSupervisor routes_;
  RoutePlanner planner_;
  std::vector<costmap::GroundReading> unlearned_;// readings not yet on the planner's map
  double last_learned_{};// [s] simulated time of the last readings sent to the planner
  std::size_t readings_learned_{};
};

}// namespace planning
