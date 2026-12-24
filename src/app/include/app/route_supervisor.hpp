#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

#include "app/app_settings.hpp"
#include "app/route_gate.hpp"
#include "app/route_planner.hpp"

namespace app {

// What became of a planner's answer.
enum class Taken {
  dropped,// nothing: it proposes no route, or the vehicle moved on to other business
  waiting,// the route waits for approval
  accepted,// the vehicle drives the route when it comes to the place where the route starts (see advance)
  applied// the vehicle drives the route
};

// The control side of route planning. It asks the planner for routes, and takes the answers to the guidance through the
// approval gate: only an approved route reaches the guidance. It never waits for the planner. While the planner works,
// the guidance drives, stops or holds as it does without a planner.
// - It asks for one route at a time. A newer request of the operator takes the place of the one before. Answers to
//   other requests than the last are dropped.
// - It asks for a way around from a place on the course where the vehicle can stop (GuidanceRunner::waiting_place). The
//   vehicle drives on to that place and waits there for the answer and for the approval. So the way around starts where
//   the vehicle is, however long both take.
// - An answer for the rest of a route is dropped when the vehicle no longer drives that route.
class RouteSupervisor
{
public:
  explicit RouteSupervisor(bool auto_approve) : gate_{ auto_approve } {}

  // The request for a route of the operator. Throws std::invalid_argument for a route that makes no course: fewer than
  // two distinct waypoints, or an append to a closed route.
  // - A route that replaces the course starts at the vehicle's position.
  // - A route that is appended is the course that the guidance follows after the append (see
  //   GuidanceRunner::waypoints_after_append).
  // The planner builds the course. The request has only its waypoints, so a long route does not hold the control side.
  template<typename Simulation> auto request(const Simulation& simulation, RouteRequest route) -> PlanRequest
  {
    return request(simulation, std::move(route), simulation.measured_state());
  }

  // Gives the vehicle an accepted way around when it comes to the place where the way starts. Call it after each step.
  // True when the vehicle took the route.
  template<typename Simulation> auto advance(Simulation& simulation) -> bool
  {
    const bool planning_way = planning() and place_;
    const bool way_waits = way_ or (gate_.pending() and place_);
    if (not planning_way and not way_waits) { place_.reset(); }
    if (place_ and not drives(simulation, place_->route)) { drop_way(); }
    if (simulation.guidance().mission()) {
      simulation.wait_at(place_ ? std::optional<double>{ place_->distance } : std::nullopt);
    }
    if (not way_ or not at_place(simulation)) { return false; }
    auto released = std::exchange(way_, std::nullopt);
    const auto place = *std::exchange(place_, std::nullopt);
    const auto vehicle = simulation.measured_state();
    constexpr double off_place = 3.0;// [m]
    if (simulation.guidance().status().zone_breach.has_value() != place.in_zone
        or std::hypot(vehicle.x - place.vehicle.x, vehicle.y - place.vehicle.y) > off_place) {
      // Something moved the vehicle. It asks again from where it is.
      blocked_before_ = false;
      return false;
    }
    apply(simulation, std::move(*released));
    return true;
  }

  // The request for the rest of the route when the vehicle cannot drive it as it is: after a block or a hold at an
  // impasse. Call it after each step. Empty when there is nothing to ask, and while the planner works on a request.
  // - After a lethal block, the request has the lethal ground that the vehicle sensed. The guidance finds a block as
  //   far ahead as its local map reaches, so the vehicle is still driving and has room to turn. Until a new route
  //   comes, it stops short of the lethal ground.
  // - A new route that is still blocked asks again, from where the vehicle is now.
  // - A vehicle that stands in a zone breach asks for a way out.
  // - The planner knows the zones. So a zone on the course needs no sensed ground, but a way around, as a hold does.
  template<typename Simulation> auto replan_request(const Simulation& simulation) -> std::optional<PlanRequest>
  {
    if (planning() or way_) { return std::nullopt; }
    if (auto way_out = way_out_request(simulation)) { return way_out; }
    const auto& status = simulation.guidance().status();
    const bool new_route = status.route != last_route_;
    last_route_ = status.route;
    const bool block_starts = status.blocked.has_value() and (new_route or not blocked_before_);
    blocked_before_ = status.blocked.has_value();
    const auto holds = static_cast<std::size_t>(std::ranges::count_if(status.impasse_reports,
      [](const auto& report) { return report.evidence.kind == control::ImpasseEvidenceKind::held; }));
    const bool hold_starts = holds > holds_before_;
    holds_before_ = holds;
    const bool stands_at_last_replan = new_route and tried_at(simulation.measured_state());
    if (block_starts and not stands_at_last_replan and status.blocked->kind == control::ImpasseKind::lethal_ground) {
      return rest_of_route(simulation, PlanReason::lethal_block);
    }
    if (block_starts or (hold_starts and not status.blocked)) {
      if (gate_.pending() or tried_at(simulation.measured_state())) { return std::nullopt; }
      return rest_of_route(simulation, PlanReason::hold);
    }
    return std::nullopt;
  }

  // The request for the planner's verdict on the rest of the route, for the first impasse report of the guidance that
  // has none. Call it after each step. Empty when there is nothing to ask, and while the planner works on such a request.
  // The guidance starts its reports again on a new route. The verdicts then start again too.
  template<typename Simulation> auto verdict_request(const Simulation& simulation) -> std::optional<VerdictRequest>
  {
    const auto& guidance = simulation.guidance();
    const auto& reports = guidance.status().impasse_reports;
    if (guidance.status().route != verdicts_route_ or reports.size() < verdicts_.size() + (judging_ ? 1 : 0)) {
      verdicts_route_ = guidance.status().route;
      verdicts_.clear();
      judging_.reset();
    }
    if (judging_ or reports.size() == verdicts_.size() or not guidance.mission()) { return std::nullopt; }
    const auto& course = guidance.mission()->course();
    judging_ = ++last_verdict_id_;
    return VerdictRequest{ .id = *judging_,
      .waypoints = course.waypoints(),
      .closure = control::path_closure(course.path().is_closed()),
      .profile = course.profile(),
      .report = reports[verdicts_.size()] };
  }

  // Takes the planner's verdict. A verdict on other than the last request is dropped.
  void take_verdict(RouteVerdict verdict)
  {
    if (not judging_ or verdict.request.id != *judging_) { return; }
    judging_.reset();
    verdicts_.push_back(std::move(verdict));
  }

  // The planner's verdicts on the impasse reports of the guidance, in their order. The last reports can have none yet.
  [[nodiscard]] auto verdicts() const -> const std::vector<RouteVerdict>& { return verdicts_; }

  // Drops what was planned with the zones as they were. Call it when the guidance and the planner have the new zones.
  // - A block on the course asks for a way around again: the change can open one.
  // - The pending route of the operator needs a new verdict. This gives the request for it.
  template<typename Simulation> auto zones_changed(const Simulation& simulation) -> std::optional<PlanRequest>
  {
    blocked_before_ = false;
    last_replan_.reset();
    const bool way_out_waits = gate_.pending() and gate_.pending()->leaves_zone;
    if (not planning()) { way_out_from_.reset(); }
    auto pending = gate_.reject();
    if (way_out_waits) { return std::nullopt; }
    if (place_) {
      waiting_for_.reset();
      drop_way();
      return std::nullopt;
    }
    // The planner starts the request that it works on again by itself.
    if (not pending or planning()) { return std::nullopt; }
    return request(simulation, std::move(*pending));
  }

  // Takes the planner's answer to the vehicle, through the gate.
  template<typename Simulation> auto take(Simulation& simulation, PlanResult result) -> Taken
  {
    if (not waiting_for_ or result.request.id != *waiting_for_) { return Taken::dropped; }
    waiting_for_.reset();
    if (not result.preview) { return Taken::dropped; }
    const bool way_out = result.request.reason == PlanReason::zone_breach;
    if (way_out and not stands_in_breach(simulation)) { return Taken::dropped; }
    if (result.request.reason != PlanReason::operator_route and not way_out) {
      if (not drives(simulation, result.request.vehicle_route)) { return Taken::dropped; }
      ++replans_;
      last_replan_ = costmap::Point{ .x = result.request.vehicle.x, .y = result.request.vehicle.y };
    }
    last_preview_ = std::move(result.preview);
    auto released = gate_.submit(*last_preview_);
    if (not released) { return Taken::waiting; }
    return release(simulation, std::move(*released)) ? Taken::applied : Taken::accepted;
  }

  // Releases the pending route. The vehicle drives a way around from the place where it starts (see advance), and any
  // other route at once. False when no route waits.
  template<typename Simulation> auto approve(Simulation& simulation) -> bool
  {
    auto released = gate_.approve();
    if (not released) { return false; }
    (void)release(simulation, std::move(*released));
    return true;
  }

  // Whether the planner works on a request.
  [[nodiscard]] auto planning() const -> bool { return waiting_for_.has_value(); }
  // The routes that came from replan requests.
  [[nodiscard]] auto replans() const -> int { return replans_; }

  // Drops the pending route and gives it back for editing.
  auto reject() -> std::optional<RouteRequest> { return gate_.reject(); }
  // Drops the pending route and the requests that the planner works on, for example when the vehicle moves to the start
  // of another course.
  void clear_pending()
  {
    (void)gate_.reject();
    waiting_for_.reset();
    judging_.reset();
    drop_way();
  }
  void set_auto_approve(bool auto_approve) { gate_.set_auto_approve(auto_approve); }

  [[nodiscard]] auto gate() const -> const RouteGate& { return gate_; }
  // The preview of the last route that the planner proposed, approved or not.
  [[nodiscard]] auto last_preview() const -> const std::optional<RoutePreview>& { return last_preview_; }

private:
  // Where the vehicle waits for a way around, and where the way starts.
  struct Place
  {
    double distance{};// [m] along the course of `route`
    control::VehicleState vehicle;
    int route{};
    bool in_zone{};
    bool at_waypoint{};// the way starts at a waypoint of the operator
  };

  template<typename Simulation> static auto drives(const Simulation& simulation, int route) -> bool
  {
    return simulation.guidance().mission() and simulation.guidance().status().route == route;
  }

  template<typename Simulation> [[nodiscard]] auto at_place(const Simulation& simulation) const -> bool
  {
    constexpr double before = 1.5;// [m] so that the vehicle need not stop there
    const auto& params = simulation.guidance().params();
    const bool at_rest = std::abs(simulation.measured_state().speed) < params.stopped_speed;
    // A waypoint of the operator counts only when the vehicle passes it within the tolerance.
    const double near = place_->at_waypoint and not at_rest ? params.waypoint_tolerance : before;
    const auto& mission = *simulation.guidance().mission();
    const auto& path = mission.course().path();
    double gap = place_->distance - path.normalize_distance(mission.progress());
    if (path.is_closed()) { gap = std::remainder(gap, path.length()); }
    return gap <= near;
  }

  // Gives the vehicle a released route, at once or at the place where it starts. True when the vehicle has it.
  template<typename Simulation> auto release(Simulation& simulation, RoutePreview released) -> bool
  {
    if (place_) {
      way_ = std::move(released);
      return advance(simulation);
    }
    apply(simulation, std::move(released));
    return true;
  }

  // The request for a way out of the zone that the vehicle stands in, once for each place where it stops. The operator
  // can drive it out too, so a command that leads out needs no other way.
  template<typename Simulation> auto way_out_request(const Simulation& simulation) -> std::optional<PlanRequest>
  {
    const auto& guidance = simulation.guidance();
    if (way_out_from_ and not stands_in_breach(simulation)) {
      way_out_from_.reset();
      if (gate_.pending() and gate_.pending()->leaves_zone) { (void)gate_.reject(); }
    }
    const auto& status = guidance.status();
    const auto vehicle = simulation.measured_state();
    const bool drives_out = guidance.leaving_zone() and not status.held_short;
    const bool at_rest = std::abs(vehicle.speed) < guidance.params().stopped_speed;
    if (way_out_from_ or not status.zone_breach or drives_out or not at_rest or gate_.pending()) { return std::nullopt; }
    way_out_from_ = vehicle;
    return ask({ .id = 0,
      .reason = PlanReason::zone_breach,
      .route = {},
      .drawn = {},
      .profile = simulation.config().speed_profile,
      .vehicle = vehicle,
      .vehicle_route = status.route,
      .learned = control::learned_ground(simulation.ground()),
      .sensed_lethal = {} });
  }

  // Whether the vehicle is still in the zone, at the place where it asked for a way out.
  template<typename Simulation> [[nodiscard]] auto stands_in_breach(const Simulation& simulation) const -> bool
  {
    constexpr double same_place = 1.0;// [m]
    const auto vehicle = simulation.measured_state();
    return way_out_from_ and simulation.guidance().status().zone_breach
           and std::hypot(vehicle.x - way_out_from_->x, vehicle.y - way_out_from_->y) < same_place;
  }

  void drop_way()
  {
    way_.reset();
    place_.reset();
  }

  auto ask(PlanRequest request) -> PlanRequest
  {
    drop_way();
    request.id = ++last_id_;
    waiting_for_ = request.id;
    return request;
  }

  // The request for a route that starts at `vehicle`.
  template<typename Simulation>
  auto request(const Simulation& simulation, RouteRequest route, const control::VehicleState& vehicle) -> PlanRequest
  {
    const bool append = route.mode == RouteMode::append;
    const auto closure = append ? control::PathClosure::open : route.closure;
    auto drawn = control::distinct_waypoints(append ? simulation.guidance().waypoints_after_append(route.waypoints)
                                                    : replacement_waypoints(route.waypoints, closure, vehicle),
      closure);
    if (drawn.size() < 2) { throw std::invalid_argument("a route needs at least two distinct waypoints"); }
    const auto appended_from = append ? drawn.size() - std::min(drawn.size(), route.waypoints.size()) : 0;
    return ask({ .id = 0,
      .reason = PlanReason::operator_route,
      .route = std::move(route),
      .drawn = std::move(drawn),
      .closure = closure,
      .appended_from = appended_from,
      .profile = simulation.config().speed_profile,
      .vehicle = vehicle,
      .vehicle_route = simulation.guidance().status().route,
      .learned = control::learned_ground(simulation.ground()),
      .sensed_lethal = {} });
  }

  // Whether the vehicle asked for the last way around near here. A vehicle that holds there did not get away with it.
  [[nodiscard]] auto tried_at(const control::VehicleState& vehicle) const -> bool
  {
    constexpr double same_place = 2.0;// [m]
    return last_replan_
           and std::hypot(vehicle.x - last_replan_->x, vehicle.y - last_replan_->y) < same_place;
  }

  // The request for the waypoints of the course past the waiting place, without the searched ones. On a closed course:
  // all of them, from the next one. Empty when no course is left: no waypoint, or only one next to the waiting place.
  template<typename Simulation>
  auto rest_of_route(const Simulation& simulation, PlanReason reason) -> std::optional<PlanRequest>
  {
    const auto& guidance = simulation.guidance();
    const auto place = guidance.waiting_place();
    if (not place) { return std::nullopt; }
    const auto& mission = *guidance.mission();
    const auto& course = mission.course();
    const auto& waypoints = course.waypoints();
    const auto knots = course.path().knots();
    const bool closed = course.path().is_closed();
    const auto count = waypoints.size();
    auto next = mission.next_waypoint() % count;
    std::size_t left = closed ? count : count - next;
    const double distance = course.path().normalize_distance(place->distance);
    const double from = course.path().normalize_distance(mission.progress());
    // The vehicle passes these waypoints before it comes to the place.
    while (left > 1 and knots[next].distance >= from and knots[next].distance < distance) {
      next = (next + 1) % count;
      if (not closed) { --left; }
    }
    std::vector<control::Waypoint> rest;
    rest.reserve(left);
    for (std::size_t i = 0; i < left; ++i) {
      const auto& waypoint = waypoints[(next + i) % count];
      if (waypoint.kind != control::WaypointKind::searched) { rest.push_back(waypoint); }
    }
    // A vehicle that waits next to the last waypoint has no route left to plan.
    if (replacement_waypoints(rest, control::path_closure(closed), place->vehicle).size() < 2) { return std::nullopt; }
    const auto count_left = rest.size();
    auto request = this->request(simulation,
      { .waypoints = std::move(rest), .closure = control::path_closure(closed), .mode = RouteMode::replace },
      place->vehicle);
    request.reason = reason;
    const auto* local = guidance.local_costmap();
    if (local and reason == PlanReason::lethal_block) { request.sensed_lethal = lethal_cells(*local); }
    place_ = Place{ .distance = distance,
      .vehicle = place->vehicle,
      .route = guidance.status().route,
      .in_zone = guidance.status().zone_breach.has_value(),
      .at_waypoint = not closed and request.drawn.size() == count_left };
    return request;
  }

  template<typename Simulation> static void apply(Simulation& simulation, RoutePreview released)
  {
    if (released.request.mode == RouteMode::append) {
      const auto& waypoints = released.course.waypoints();
      const auto kept = static_cast<std::ptrdiff_t>(std::min(released.appended_from, waypoints.size()));
      const std::vector<control::Waypoint> added{ waypoints.begin() + kept, waypoints.end() };
      simulation.append_course(released.take_driven_course(), added);
    } else {
      simulation.follow_course(released.take_driven_course());
    }
  }

  RouteGate gate_;
  std::optional<RoutePreview> last_preview_;
  std::optional<Place> place_;// while a way around is planned, waits for approval, or waits for the vehicle
  std::optional<RoutePreview> way_;// a released way around, until the vehicle comes to place_
  std::optional<control::VehicleState> way_out_from_;// where the vehicle stood in a zone when it asked for a way out
  std::uint64_t last_id_{ 0 };
  std::optional<std::uint64_t> waiting_for_;// the request that the planner works on
  bool blocked_before_{ false };
  int last_route_{ 0 };// the route of the vehicle at the last call of replan_request
  std::size_t holds_before_{ 0 };// the held reports of the guidance at the last call of replan_request
  std::optional<costmap::Point> last_replan_;// where the vehicle was when it asked for the last way around that it took
  int replans_{ 0 };
  std::uint64_t last_verdict_id_{ 0 };
  std::optional<std::uint64_t> judging_;// the verdict request that the planner works on
  int verdicts_route_{ 0 };// the route of the vehicle that verdicts_ belong to
  std::vector<RouteVerdict> verdicts_;
};

}// namespace app
