#pragma once

#include <algorithm>
#include <cmath>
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
// - With the planner's map, route search changes the legs that are impassable as drawn (see shape_route): the vehicle
//   drives the searched course when the route is approved. Search of an append starts at the leg that joins it.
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

  // When the guidance finds lethal ground on its course (a block), puts the lethal ground of its local map onto the
  // planner's map as sensed ground, and sends the rest of the route from the vehicle: its waypoints not yet passed,
  // without the searched ones. Route search then goes around the sensed ground, and the new route passes the approval
  // gate. The guidance finds a block as far ahead as its local map reaches, so the vehicle is still driving and has
  // room to turn. Until a new route comes, the vehicle stops short of the lethal ground. True when it sent a route.
  template<typename Simulation> auto replan(Simulation& simulation) -> bool
  {
    const bool blocked = simulation.guidance().status().blocked.has_value();
    const bool starts = blocked and not blocked_before_;
    blocked_before_ = blocked;
    if (not starts or not map_) { return false; }
    if (const auto* local = simulation.guidance().local_costmap()) { map_->add_sensed(*local); }
    auto request = rest_of_route(simulation);
    if (not request) { return false; }
    (void)send(simulation, std::move(*request));
    ++replans_;
    return true;
  }

  // The routes that replan sent.
  [[nodiscard]] auto replans() const -> int { return replans_; }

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
    const bool append = request.mode == RouteMode::append;
    const auto closure = append ? control::PathClosure::open : request.closure;
    const control::Course drawn = append ? simulation.guidance().append_course(request.waypoints)
                                         : control::Course{ replacement_waypoints(request.waypoints,
                                                              request.closure,
                                                              vehicle_of(simulation).state()),
                                             request.closure,
                                             simulation.config().speed_profile };
    const auto& profile = drawn.profile();
    auto waypoints = drawn.waypoints();
    // An append adds its waypoints after the ones that the course keeps. Search starts at the leg that joins them.
    const auto appended_from = append ? waypoints.size() - std::min(waypoints.size(), request.waypoints.size()) : 0;
    std::vector<ShapedLeg> shaped_legs;
    if (map_) {
      const auto first_leg = appended_from > 0 ? appended_from - 1 : 0;
      // A replacement from the vehicle starts on the vehicle's heading.
      const auto& vehicle = vehicle_of(simulation).state();
      const bool from_vehicle = not append and std::hypot(waypoints.front().x - vehicle.x, waypoints.front().y - vehicle.y) < 1e-6;
      const auto start_yaw = from_vehicle ? std::optional<double>{ vehicle.yaw } : std::nullopt;
      auto shaped = shape_route(waypoints, closure, profile, learned, *map_, map_->search(), first_leg, start_yaw);
      waypoints = std::move(shaped.waypoints);
      shaped_legs = std::move(shaped.legs);
    }
    control::Course course{ waypoints, closure, profile };
    auto verdict = map_.transform([&](const PlannerMap& map) { return map.judge(course.path()); });
    auto preview = preview_route(std::move(request), std::move(course), learned, verdict);
    preview.shaped_legs = std::move(shaped_legs);
    preview.appended_from = appended_from;
    return preview;
  }

  // The waypoints of the course that the vehicle has not passed, without the searched ones. On a closed course: all of
  // them, from the next one. Empty when none is left.
  template<typename Simulation> static auto rest_of_route(const Simulation& simulation) -> std::optional<RouteRequest>
  {
    const auto& mission = simulation.guidance().mission();
    if (not mission) { return std::nullopt; }
    const auto& waypoints = mission->course().waypoints();
    const bool closed = mission->course().path().is_closed();
    const auto next = mission->next_waypoint() % waypoints.size();
    std::vector<control::Waypoint> rest;
    const auto count = closed ? waypoints.size() : waypoints.size() - next;
    for (std::size_t i = 0; i < count; ++i) {
      const auto& waypoint = waypoints[(next + i) % waypoints.size()];
      if (waypoint.kind != control::WaypointKind::searched) { rest.push_back(waypoint); }
    }
    if (rest.empty()) { return std::nullopt; }
    return RouteRequest{ .waypoints = std::move(rest), .closure = control::path_closure(closed), .mode = RouteMode::replace };
  }

  template<typename Simulation> static void apply(Simulation& simulation, const RoutePreview& released)
  {
    const auto& request = released.request;
    const auto& waypoints = released.course.waypoints();
    if (request.mode == RouteMode::append) {
      const auto kept = static_cast<std::ptrdiff_t>(std::min(released.appended_from, waypoints.size()));
      const auto first = waypoints.begin() + kept;
      simulation.append_waypoints({ first, waypoints.end() });
    } else {
      simulation.follow_waypoints(waypoints, request.closure);
    }
  }

  RouteGate gate_;
  std::optional<PlannerMap> map_;
  std::optional<RoutePreview> last_preview_;
  bool blocked_before_{ false };
  int replans_{ 0 };
};

}// namespace app
