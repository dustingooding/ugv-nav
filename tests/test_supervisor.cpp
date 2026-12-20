#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <stdexcept>
#include <vector>

#include "app/app_settings.hpp"
#include "app/planner_map.hpp"
#include "app/supervisor.hpp"
#include "shipped_vehicles.hpp"

using Catch::Approx;

namespace {
auto f150_simulation() -> app::AckermannSimulation
{
  auto settings = shipped::settings();
  settings.vehicle = "f150";
  return std::get<app::AckermannSimulation>(app::make_simulation(settings, { .x = 0.0, .y = 0.0, .yaw = 0.0 }));
}

auto open_route(std::vector<control::Waypoint> waypoints, app::RouteMode mode = app::RouteMode::replace)
  -> app::RouteRequest
{
  return { .waypoints = std::move(waypoints), .closure = control::PathClosure::open, .mode = mode };
}

const std::vector<control::Waypoint> first_route{ { 0, 0 }, { 60, 0 } };
const std::vector<control::Waypoint> second_route{ { 0, 0 }, { 40, 30 } };

auto course_end(const app::AckermannSimulation& simulation) -> control::Waypoint
{
  return simulation.guidance().mission()->course().waypoints().back();
}
}// namespace

TEST_CASE("A route that waits for approval leaves the vehicle on its course", "[supervisor]")
{
  auto simulation = f150_simulation();
  app::Supervisor supervisor{ true };
  (void)supervisor.send(simulation, open_route(first_route));
  supervisor.set_auto_approve(false);

  const bool applied = supervisor.send(simulation, open_route(second_route));

  CHECK_FALSE(applied);
  CHECK(supervisor.gate().pending().has_value());
  CHECK(course_end(simulation).x == Approx(60.0));
  CHECK(simulation.guidance().status().route == 1);
}

TEST_CASE("An approved route becomes the course of the vehicle", "[supervisor]")
{
  auto simulation = f150_simulation();
  app::Supervisor supervisor{ false };
  (void)supervisor.send(simulation, open_route(second_route));

  CHECK(supervisor.approve(simulation));

  CHECK_FALSE(supervisor.gate().pending().has_value());
  CHECK(course_end(simulation).y == Approx(30.0));
}

TEST_CASE("A rejected route leaves the course of the vehicle and comes back for editing", "[supervisor]")
{
  auto simulation = f150_simulation();
  app::Supervisor supervisor{ true };
  (void)supervisor.send(simulation, open_route(first_route));
  supervisor.set_auto_approve(false);
  (void)supervisor.send(simulation, open_route(second_route));

  const auto rejected = supervisor.reject();

  REQUIRE(rejected.has_value());
  CHECK(rejected->waypoints.back().y == Approx(30.0));
  CHECK(course_end(simulation).x == Approx(60.0));
}

TEST_CASE("With auto-approve, a route reaches the vehicle at once", "[supervisor]")
{
  auto simulation = f150_simulation();
  app::Supervisor supervisor{ true };

  CHECK(supervisor.send(simulation, open_route(second_route)));

  CHECK(course_end(simulation).y == Approx(30.0));
  CHECK_FALSE(supervisor.gate().pending().has_value());
}

TEST_CASE("An open route that starts away from the vehicle starts at the vehicle", "[supervisor]")
{
  auto simulation = f150_simulation();
  app::Supervisor supervisor{ true };

  (void)supervisor.send(simulation, open_route({ { 20, 10 }, { 60, 10 } }));

  const auto& waypoints = simulation.guidance().mission()->course().waypoints();
  REQUIRE(waypoints.size() == 3);
  CHECK(waypoints.front().x == Approx(0.0));
  CHECK(waypoints.front().y == Approx(0.0));
}

TEST_CASE("The preview is the course that the vehicle drives when the route is approved", "[supervisor]")
{
  auto simulation = f150_simulation();
  app::Supervisor supervisor{ false };
  (void)supervisor.send(simulation, open_route({ { 20, 10 }, { 60, 10 } }));
  const double previewed = supervisor.gate().pending()->course.path().length();

  (void)supervisor.approve(simulation);

  CHECK(simulation.guidance().mission()->course().path().length() == Approx(previewed));
}

TEST_CASE("An appended route waits at the gate, then joins the course", "[supervisor]")
{
  auto simulation = f150_simulation();
  app::Supervisor supervisor{ true };
  (void)supervisor.send(simulation, open_route(first_route));
  supervisor.set_auto_approve(false);

  (void)supervisor.send(simulation, open_route({ { 100, 20 } }, app::RouteMode::append));
  CHECK(course_end(simulation).x == Approx(60.0));
  (void)supervisor.approve(simulation);

  CHECK(course_end(simulation).x == Approx(100.0));
  CHECK(simulation.guidance().status().route == 2);
}

TEST_CASE("The preview of a route that the vehicle cannot turn names the impasse before approval", "[supervisor]")
{
  auto simulation = f150_simulation();
  app::Supervisor supervisor{ false };
  // A hairpin 3 m wide: tighter than the full lock of the F-150.
  (void)supervisor.send(simulation, open_route({ { 0, 0 }, { 30, 0 }, { 31.5, 1.5 }, { 30, 3 }, { 0, 3 } }));

  REQUIRE(supervisor.gate().pending().has_value());
  const auto& preview = *supervisor.gate().pending();
  REQUIRE(preview.impasse.has_value());
  CHECK(preview.impasse->kind == control::ImpasseKind::turn);
  CHECK(supervisor.last_preview().has_value());
}

TEST_CASE("An appended route on a closed course is refused", "[supervisor]")
{
  auto simulation = f150_simulation();
  app::Supervisor supervisor{ true };
  (void)supervisor.send(simulation,
    { .waypoints = { { 0, 0 }, { 30, 0 }, { 30, 30 } }, .closure = control::PathClosure::closed, .mode = app::RouteMode::replace });

  CHECK_THROWS_AS(supervisor.send(simulation, open_route({ { 50, 50 } }, app::RouteMode::append)), std::invalid_argument);
}

TEST_CASE("The preview of a route across a cliff on the planner's map names the lethal ground", "[supervisor]")
{
  auto settings = shipped::settings();
  settings.vehicle = "f150";
  settings.terrain = "cliffs";
  for (auto& terrain : settings.terrains) { terrain.confidence = 1.0; }
  for (auto& surface : settings.surfaces) { surface.confidence = 1.0; }
  auto simulation =
    std::get<app::AckermannSimulation>(app::make_simulation(settings, { .x = 45.0, .y = 0.0, .yaw = -M_PI / 2.0 }));
  app::Supervisor supervisor{ false };
  supervisor.set_map(app::PlannerMap::build(settings));

  (void)supervisor.send(simulation, open_route({ { 45, 0 }, { 45, -40 } }));

  REQUIRE(supervisor.last_preview().has_value());
  const auto& preview = *supervisor.last_preview();
  REQUIRE(preview.impasse.has_value());
  CHECK(preview.impasse->kind == control::ImpasseKind::lethal_ground);
  CHECK(preview.cost.has_value());
}
