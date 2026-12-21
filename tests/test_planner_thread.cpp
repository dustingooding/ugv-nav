#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <chrono>
#include <cmath>
#include <optional>
#include <thread>
#include <vector>

#include "app/planner_thread.hpp"
#include "app/route_supervisor.hpp"
#include "app/supervisor.hpp"
#include "shipped_vehicles.hpp"

using namespace std::chrono_literals;
using Catch::Approx;

namespace {
auto f150_on(const std::string& terrain) -> app::AppSettings
{
  auto settings = shipped::settings();
  settings.vehicle = "f150";
  settings.terrain = terrain;
  return settings;
}

auto with_pond(app::AppSettings settings) -> app::AppSettings
{
  settings.zone_sets = { { .name = "test",
    .description = {},
    .zones = { { "pond", costmap::ZoneKind::keep_out, { { 40, -6 }, { 50, -6 }, { 50, 6 }, { 40, 6 } } } } } };
  settings.zone_set = "test";
  return settings;
}

auto simulation_at(const app::AppSettings& settings, const control::VehicleState& start) -> app::AckermannSimulation
{
  return std::get<app::AckermannSimulation>(app::make_simulation(settings, start));
}

auto open_route(std::vector<control::Waypoint> waypoints) -> app::RouteRequest
{
  return { .waypoints = std::move(waypoints), .closure = control::PathClosure::open, .mode = app::RouteMode::replace };
}

auto answer_of(app::PlannerThread& planner, std::chrono::seconds limit = 60s) -> std::optional<app::PlanResult>
{
  const auto end = std::chrono::steady_clock::now() + limit;
  while (std::chrono::steady_clock::now() < end) {
    if (auto result = planner.take()) { return result; }
    std::this_thread::sleep_for(1ms);
  }
  return std::nullopt;
}

const std::vector<control::Waypoint> through_the_pond{ { 0, 0 }, { 90, 0 } };
}// namespace

TEST_CASE("The planner's thread answers a request with a searched route, which the vehicle takes", "[planner_thread]")
{
  const auto settings = with_pond(f150_on("flat"));
  auto simulation = simulation_at(settings, {});
  app::RouteSupervisor routes{ true };
  app::PlannerThread planner;
  planner.set_world(settings);

  planner.submit(routes.request(simulation, open_route(through_the_pond)));
  CHECK(routes.planning());
  auto result = answer_of(planner);
  REQUIRE(result.has_value());

  CHECK(routes.take(simulation, std::move(*result)) == app::Taken::applied);
  CHECK_FALSE(routes.planning());
  CHECK_FALSE(routes.last_preview()->shaped_legs.empty());
  CHECK(simulation.guidance().status().route == 1);
}

TEST_CASE("The planner's thread answers only the newest request", "[planner_thread]")
{
  const auto settings = with_pond(f150_on("flat"));
  const auto simulation = simulation_at(settings, {});
  app::RouteSupervisor routes{ true };
  app::PlannerThread planner;
  planner.set_world(settings);

  planner.submit(routes.request(simulation, open_route(through_the_pond)));
  const auto newest = routes.request(simulation, open_route({ { 0, 0 }, { 0, 40 } }));
  planner.submit(newest);

  const auto result = answer_of(planner);
  REQUIRE(result.has_value());
  CHECK(result->request.id == newest.id);
  std::this_thread::sleep_for(50ms);
  CHECK_FALSE(planner.take().has_value());
}

TEST_CASE("A cancelled request gets no answer, and the next one does", "[planner_thread]")
{
  const auto settings = with_pond(f150_on("flat"));
  const auto simulation = simulation_at(settings, {});
  app::RouteSupervisor routes{ true };
  app::PlannerThread planner;
  planner.set_world(settings);

  planner.submit(routes.request(simulation, open_route(through_the_pond)));
  planner.cancel();
  CHECK_FALSE(answer_of(planner, 3s).has_value());

  planner.submit(routes.request(simulation, open_route({ { 0, 0 }, { 0, 40 } })));
  CHECK(answer_of(planner).has_value());
}

TEST_CASE("A request that waits when the world changes is answered on the new map", "[planner_thread]")
{
  const auto dry = f150_on("flat");
  const auto simulation = simulation_at(dry, {});
  app::RouteSupervisor routes{ true };
  app::PlannerThread planner;
  planner.set_world(dry);

  planner.submit(routes.request(simulation, open_route(through_the_pond)));
  planner.set_world(with_pond(dry));

  const auto result = answer_of(planner);
  REQUIRE(result.has_value());
  REQUIRE(result->preview.has_value());
  CHECK_FALSE(result->preview->shaped_legs.empty());
}

TEST_CASE("The planner stops a search that nobody waits for", "[planner_thread]")
{
  app::RoutePlanner planner;
  planner.set_map(app::PlannerMap::build(with_pond(f150_on("flat"))));
  const auto simulation = simulation_at(f150_on("flat"), {});
  app::RouteSupervisor routes{ true };

  const auto result = planner.plan(routes.request(simulation, open_route(through_the_pond)), [] { return true; });

  REQUIRE(result.preview.has_value());
  CHECK(result.preview->shaped_legs.empty());
}

TEST_CASE("The supervisor drops an answer that comes after the plans were cleared", "[planner_thread]")
{
  auto simulation = simulation_at(f150_on("flat"), {});
  app::RouteSupervisor routes{ true };
  const app::RoutePlanner planner;
  auto late = planner.plan(routes.request(simulation, open_route({ { 0, 0 }, { 40, 0 } })));

  routes.clear_pending();

  CHECK(routes.take(simulation, std::move(late)) == app::Taken::dropped);
  CHECK_FALSE(simulation.guidance().mission().has_value());
}

TEST_CASE("With no answer from the planner, a vehicle stops short of a zone on its course and holds", "[planner_thread]")
{
  const auto settings = with_pond(f150_on("flat"));
  auto simulation = simulation_at(settings, {});
  app::RouteSupervisor routes{ true };
  simulation.follow_waypoints(through_the_pond, control::PathClosure::open);
  simulation.set_gear(control::Gear::drive);

  int requests = 0;
  while (simulation.time() < 40.0) {
    simulation.step();
    (void)routes.advance(simulation);
    if (routes.replan_request(simulation)) { ++requests; }
  }

  CHECK(requests == 1);
  CHECK(simulation.guidance().status().held_short);
  CHECK_FALSE(simulation.guidance().status().zone_breach.has_value());
}

TEST_CASE("The supervisor drops a way around for a route that the vehicle no longer drives", "[planner_thread]")
{
  const auto settings = with_pond(f150_on("flat"));
  auto simulation = simulation_at(settings, {});
  app::RouteSupervisor routes{ true };
  app::RoutePlanner planner;
  planner.set_map(app::PlannerMap::build(settings));
  simulation.follow_waypoints(through_the_pond, control::PathClosure::open);
  simulation.set_gear(control::Gear::drive);
  std::optional<app::PlanRequest> request;
  while (not request and simulation.time() < 40.0) {
    simulation.step();
    request = routes.replan_request(simulation);
  }
  REQUIRE(request.has_value());

  simulation.command_heading_speed({ .heading = 1.5, .speed = 1.0 });

  CHECK(routes.take(simulation, planner.plan(std::move(*request))) == app::Taken::dropped);
  CHECK_FALSE(simulation.guidance().mission().has_value());
}

namespace {
struct LateAnswer
{
  bool arrived{};
  bool breached{};
  bool held_short{};
  double x{};
};

// Drives `vehicle` toward the pond. The way around comes `delay` seconds after the vehicle asks for it.
auto drive_with_late_answers(const std::string& vehicle, const std::string& surface, double delay) -> LateAnswer
{
  auto settings = with_pond(f150_on("flat"));
  settings.vehicle = vehicle;
  settings.surface = surface;
  auto any = app::make_simulation(settings, {});
  return std::visit(
    [&](auto& simulation) {
      app::RouteSupervisor routes{ true };
      app::RoutePlanner planner;
      planner.set_map(app::PlannerMap::build(settings));
      app::apply_settings(simulation, settings);
      simulation.follow_waypoints(through_the_pond, control::PathClosure::open);
      simulation.set_gear(control::Gear::drive);
      LateAnswer outcome;
      std::optional<app::PlanResult> result;
      double answer_at = 0.0;
      while (not simulation.guidance().status().arrived and simulation.time() < 150.0) {
        simulation.step();
        (void)routes.advance(simulation);
        if (auto request = routes.replan_request(simulation)) {
          result = planner.plan(std::move(*request));
          answer_at = simulation.time() + delay;
        }
        if (result and simulation.time() >= answer_at) {
          (void)routes.take(simulation, std::move(*result));
          result.reset();
        }
        outcome.breached = outcome.breached or simulation.guidance().status().zone_breach.has_value();
      }
      outcome.arrived = simulation.guidance().status().arrived;
      outcome.held_short = simulation.guidance().status().held_short;
      outcome.x = simulation.measured_state().x;
      return outcome;
    },
    any);
}
}// namespace

namespace {
// The vehicle waits for the way around well before the zone, so it is never late.
void check_late_answers(const std::string& vehicle, const std::string& surface)
{
  for (const double delay : { 1.0, 3.0, 6.0, 10.0, 30.0 }) {
    CAPTURE(vehicle, delay, surface);
    const auto outcome = drive_with_late_answers(vehicle, surface, delay);
    CAPTURE(outcome.x, outcome.held_short);
    CHECK_FALSE(outcome.breached);
    // On ice, a vehicle can slide past the end of its route.
    CHECK((outcome.arrived or (surface == "ice" and outcome.x > 85.0)));
  }
}
}// namespace

TEST_CASE("An F-150 takes a way around a zone on dry ground however late it comes", "[planner_thread]")
{
  check_late_answers("f150", "dry");
}

TEST_CASE("An F-150 takes a way around a zone on ice however late it comes", "[planner_thread]")
{
  check_late_answers("f150", "ice");
}

TEST_CASE("An X-Maxx takes a way around a zone on dry ground however late it comes", "[planner_thread]")
{
  check_late_answers("x_maxx", "dry");
}

TEST_CASE("An X-Maxx takes a way around a zone on ice however late it comes", "[planner_thread]")
{
  check_late_answers("x_maxx", "ice");
}

TEST_CASE("A Warthog takes a way around a zone on dry ground however late it comes", "[planner_thread]")
{
  check_late_answers("warthog", "dry");
}

TEST_CASE("A Warthog takes a way around a zone on ice however late it comes", "[planner_thread]")
{
  check_late_answers("warthog", "ice");
}

TEST_CASE("The place where a way around starts is not scored as a waypoint", "[planner_thread]")
{
  auto settings = with_pond(f150_on("flat"));
  auto any = app::make_simulation(settings, {});
  auto& simulation = std::get<app::AckermannSimulation>(any);
  app::Supervisor supervisor{ true };
  supervisor.set_map(app::PlannerMap::build(settings));
  app::apply_settings(simulation, settings);
  simulation.follow_waypoints(through_the_pond, control::PathClosure::open);
  simulation.set_gear(control::Gear::drive);
  while (simulation.guidance().status().route < 2 and simulation.time() < 60.0) {
    simulation.step();
    (void)supervisor.replan(simulation);
  }
  REQUIRE(simulation.guidance().status().route == 2);
  CHECK(simulation.guidance().mission()->course().waypoints().front().kind == control::WaypointKind::searched);
}
