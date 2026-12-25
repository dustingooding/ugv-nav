#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <chrono>
#include <optional>
#include <thread>
#include <vector>

#include "planning/planner_thread.hpp"
#include "planning/route_supervisor.hpp"
#include "planning/supervisor.hpp"
#include "app/zone_input.hpp"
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

// A pond on the x axis, from 40 to 50 m.
auto with_pond(app::AppSettings settings) -> app::AppSettings
{
  settings.zone_sets = { { .name = "test",
    .description = {},
    .zones = { { "pond", costmap::ZoneKind::keep_out, { { 40, -6 }, { 50, -6 }, { 50, 6 }, { 40, 6 } } } } } };
  settings.zone_set = "test";
  return settings;
}

auto planner_on(const app::AppSettings& settings) -> planning::RoutePlanner
{
  planning::RoutePlanner planner;
  planner.set_map(planning::PlannerMap::build(app::planner_world(settings)));
  return planner;
}

const std::vector<control::Waypoint> east{ { 0, 0 }, { 90, 0 } };

// Asks for a verdict on `waypoints` from `progress` [m], for a vehicle with the speed profile of `settings`.
auto request_on(const app::AppSettings& settings,
  std::vector<control::Waypoint> waypoints,
  double progress,
  control::PathClosure closure = control::PathClosure::open) -> planning::VerdictRequest
{
  const auto simulation = std::get<app::AckermannSimulation>(app::make_simulation(settings, {}));
  return { .id = 1,
    .waypoints = std::move(waypoints),
    .closure = closure,
    .profile = simulation.config().speed_profile,
    .report = { .evidence = {}, .progress = progress, .blocked = std::nullopt } };
}

// An F-150 in Drive that its plan holds before the cliff of the shipped cliffs, until the guidance reports it.
auto held_before_the_cliff() -> app::AckermannSimulation
{
  auto simulation = std::get<app::AckermannSimulation>(
    app::make_simulation(f150_on("cliffs"), { .x = 45.0, .y = 0.0, .yaw = -1.5708 }));
  simulation.follow_waypoints({ { 45, 0 }, { 45, -25.5 } }, control::PathClosure::open);
  simulation.set_gear(control::Gear::drive);
  while (simulation.impasse_reports().empty() and simulation.time() < 60.0) { simulation.step(); }
  return simulation;
}

auto verdict_of(planning::PlannerThread& planner, std::chrono::seconds limit = 60s) -> std::optional<planning::RouteVerdict>
{
  const auto end = std::chrono::steady_clock::now() + limit;
  while (std::chrono::steady_clock::now() < end) {
    if (auto verdict = planner.take_verdict()) { return verdict; }
    std::this_thread::sleep_for(1ms);
  }
  return std::nullopt;
}
}// namespace

TEST_CASE("The planner judges the rest of a route that nothing blocks traversable", "[route_verdict]")
{
  const auto settings = f150_on("flat");

  const auto verdict = planner_on(settings).judge(request_on(settings, east, 10.0));

  CHECK(verdict.judged());
  CHECK_FALSE(verdict.impasse.has_value());
}

TEST_CASE("The planner judges the rest of a route within the grip in the evidence", "[route_verdict]")
{
  const auto settings = f150_on("incline");
  const auto planner = planner_on(settings);
  auto request = request_on(settings, { { 0, 0 }, { 60, 0 } }, 0.0);
  REQUIRE_FALSE(planner.judge(request).impasse.has_value());

  request.report.evidence.learned_grip = 0.2;

  const auto verdict = planner.judge(request);
  REQUIRE(verdict.impasse.has_value());
  CHECK(verdict.impasse->kind == control::ImpasseKind::climb);
}

TEST_CASE("The planner's verdict names a zone ahead of the vehicle, at its distance along the route", "[route_verdict]")
{
  const auto settings = with_pond(f150_on("flat"));

  const auto verdict = planner_on(settings).judge(request_on(settings, east, 10.0));

  REQUIRE(verdict.impasse.has_value());
  CHECK(verdict.impasse->kind == control::ImpasseKind::keep_out);
  CHECK(verdict.impasse->distance > 30.0);
  CHECK(verdict.impasse->distance < 40.0);
}

TEST_CASE("The planner's verdict leaves out a zone that the vehicle has passed", "[route_verdict]")
{
  const auto settings = with_pond(f150_on("flat"));

  const auto verdict = planner_on(settings).judge(request_on(settings, east, 65.0));

  CHECK_FALSE(verdict.impasse.has_value());
}

TEST_CASE("On a closed route, the planner's verdict names a zone on the way to the start", "[route_verdict]")
{
  const auto settings = with_pond(f150_on("flat"));
  // The waypoints on the x axis keep the course straight through the pond.
  const std::vector<control::Waypoint> loop{ { 0, 0 }, { 30, 0 }, { 60, 0 }, { 90, 0 }, { 90, 60 }, { 0, 60 } };

  const auto verdict = planner_on(settings).judge(request_on(settings, loop, 80.0, control::PathClosure::closed));

  REQUIRE(verdict.impasse.has_value());
  CHECK(verdict.impasse->kind == control::ImpasseKind::keep_out);
  CHECK(verdict.impasse->distance < 45.0);
}

TEST_CASE("The planner's verdict names the block of the guidance when it comes first", "[route_verdict]")
{
  const auto settings = with_pond(f150_on("flat"));
  auto request = request_on(settings, east, 10.0);
  request.report.blocked =
    control::Impasse{ .distance = 20.0, .grade = 0.0, .kind = control::ImpasseKind::lethal_ground };

  const auto verdict = planner_on(settings).judge(request);

  REQUIRE(verdict.impasse.has_value());
  CHECK(verdict.impasse->kind == control::ImpasseKind::lethal_ground);
  CHECK(verdict.impasse->distance == Approx(20.0));
}

TEST_CASE("The planner does not judge a route when it knows no ground and nothing blocks the vehicle",
  "[route_verdict]")
{
  const auto settings = f150_on("flat");
  auto request = request_on(settings, east, 10.0);
  request.profile.ground.reset();

  CHECK_FALSE(planning::RoutePlanner{}.judge(request).judged());
}

TEST_CASE("The supervisor asks for one verdict on each impasse report", "[route_verdict]")
{
  const auto simulation = held_before_the_cliff();
  REQUIRE(simulation.impasse_reports().size() == 1);
  planning::RouteSupervisor routes{ true };

  const auto request = routes.verdict_request(simulation);
  REQUIRE(request.has_value());
  CHECK_FALSE(routes.verdict_request(simulation).has_value());
  routes.take_verdict(planner_on(f150_on("cliffs")).judge(*request));

  REQUIRE(routes.verdicts().size() == 1);
  CHECK(routes.verdicts().front().impasse.has_value());
  CHECK_FALSE(routes.verdict_request(simulation).has_value());
}

TEST_CASE("The supervisor drops a verdict on a route that the vehicle no longer drives", "[route_verdict]")
{
  auto simulation = held_before_the_cliff();
  planning::RouteSupervisor routes{ true };
  const auto request = routes.verdict_request(simulation);
  REQUIRE(request.has_value());

  simulation.follow_waypoints({ { 45, 0 }, { 80, 0 } }, control::PathClosure::open);
  CHECK_FALSE(routes.verdict_request(simulation).has_value());
  routes.take_verdict(planning::RoutePlanner{}.judge(*request));

  CHECK(routes.verdicts().empty());
}

TEST_CASE("The planner's thread answers a verdict request beside a route request", "[route_verdict][planner_thread]")
{
  const auto settings = with_pond(f150_on("flat"));
  const auto simulation = std::get<app::AckermannSimulation>(app::make_simulation(settings, {}));
  planning::RouteSupervisor routes{ true };
  planning::PlannerThread planner;
  planner.set_world(app::planner_world(settings));

  planner.submit(routes.request(
    simulation, { .waypoints = east, .closure = control::PathClosure::open, .mode = planning::RouteMode::replace }));
  planner.submit(request_on(settings, east, 10.0));

  const auto verdict = verdict_of(planner);
  REQUIRE(verdict.has_value());
  CHECK(verdict->impasse.has_value());
  const auto end = std::chrono::steady_clock::now() + 60s;
  std::optional<planning::PlanResult> route;
  while (not route and std::chrono::steady_clock::now() < end) {
    route = planner.take();
    std::this_thread::sleep_for(1ms);
  }
  CHECK(route.has_value());
}

TEST_CASE("A cancelled verdict request gets no answer", "[route_verdict][planner_thread]")
{
  const auto settings = f150_on("flat");
  planning::PlannerThread planner;
  planner.set_world(app::planner_world(settings));

  planner.submit(request_on(settings, east, 10.0));
  planner.cancel();

  CHECK_FALSE(verdict_of(planner, 3s).has_value());
}
