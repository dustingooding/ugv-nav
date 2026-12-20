#pragma once

#include <optional>
#include <utility>

#include "app/app_settings.hpp"
#include "app/route_gate.hpp"

namespace app {

// Takes the operator's routes to the guidance of a simulated vehicle through the approval gate. Only an approved route
// reaches the guidance.
// - A route that replaces the course is previewed from the vehicle's position, and the vehicle drives the previewed
//   course when the route is approved.
// - A route that is appended is previewed as the course that the guidance follows after the append (see
//   GuidanceRunner::append_course). An append to a closed course throws std::invalid_argument.
class Supervisor
{
public:
  explicit Supervisor(bool auto_approve) : gate_{ auto_approve } {}

  // Sends a route. True when the vehicle took it at once (auto-approve). Otherwise it waits for approval.
  template<typename Simulation> auto send(Simulation& simulation, RouteRequest request) -> bool
  {
    last_preview_ = preview(simulation, std::move(request));
    auto released = gate_.submit(*last_preview_);
    if (not released) { return false; }
    apply(simulation, *released);
    return true;
  }

  // Gives the vehicle the pending route. False when no route waits.
  template<typename Simulation> auto approve(Simulation& simulation) -> bool
  {
    auto released = gate_.approve();
    if (not released) { return false; }
    apply(simulation, *released);
    return true;
  }

  // Drops the pending route and gives it back for editing.
  auto reject() -> std::optional<RouteRequest> { return gate_.reject(); }
  // Drops the pending route, for example when the vehicle moves to the start of another course.
  void clear_pending() { (void)gate_.reject(); }
  void set_auto_approve(bool auto_approve) { gate_.set_auto_approve(auto_approve); }
  // The traversability map that judges each route. Empty: the planner judges routes without one.
  void set_map(std::optional<PlannerMap> map) { map_ = std::move(map); }

  [[nodiscard]] auto gate() const -> const RouteGate& { return gate_; }
  // The preview of the last route sent, approved or not.
  [[nodiscard]] auto last_preview() const -> const std::optional<RoutePreview>& { return last_preview_; }

private:
  template<typename Simulation> auto preview(const Simulation& simulation, RouteRequest request) const -> RoutePreview
  {
    const auto learned = simulation.learned_ground();
    auto course = request.mode == RouteMode::append ? simulation.guidance().append_course(request.waypoints)
                                                    : control::Course{ replacement_waypoints(request.waypoints,
                                                                         request.closure,
                                                                         vehicle_of(simulation).state()),
                                                        request.closure,
                                                        simulation.config().speed_profile };
    auto verdict = map_.transform([&](const PlannerMap& map) { return map.judge(course.path()); });
    return preview_route(std::move(request), std::move(course), learned, verdict);
  }

  template<typename Simulation> static void apply(Simulation& simulation, const RoutePreview& released)
  {
    const auto& request = released.request;
    if (request.mode == RouteMode::append) {
      simulation.append_waypoints(request.waypoints);
    } else {
      simulation.follow_waypoints(released.course.waypoints(), request.closure);
    }
  }

  RouteGate gate_;
  std::optional<PlannerMap> map_;
  std::optional<RoutePreview> last_preview_;
};

}// namespace app
