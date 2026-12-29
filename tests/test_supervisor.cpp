#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>
#include <vector>

#include "app/app_settings.hpp"
#include "planning/planner_map.hpp"
#include "planning/route_planner.hpp"
#include "planning/route_supervisor.hpp"
#include "planning/supervisor.hpp"
#include "shipped_vehicles.hpp"

using Catch::Approx;

namespace {
auto f150_simulation() -> app::AckermannSimulation
{
  auto settings = shipped::settings();
  settings.vehicle = "f150";
  return std::get<app::AckermannSimulation>(app::make_simulation(settings, { .x = 0.0, .y = 0.0, .yaw = 0.0 }));
}

// Only the vehicle can know the shape of the active terrain: the planner's map states it with no confidence.
void forget_terrain(app::AppSettings& settings)
{
  std::ranges::find(settings.terrains, settings.terrain, &app::TerrainPreset::name)->confidence = 0.0;
}

auto open_route(std::vector<control::Waypoint> waypoints, planning::RouteMode mode = planning::RouteMode::replace)
  -> planning::RouteRequest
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
  planning::Supervisor supervisor{ true };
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
  planning::Supervisor supervisor{ false };
  (void)supervisor.send(simulation, open_route(second_route));

  CHECK(supervisor.approve(simulation));

  CHECK_FALSE(supervisor.gate().pending().has_value());
  CHECK(course_end(simulation).y == Approx(30.0));
}

TEST_CASE("A rejected route leaves the course of the vehicle and comes back for editing", "[supervisor]")
{
  auto simulation = f150_simulation();
  planning::Supervisor supervisor{ true };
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
  planning::Supervisor supervisor{ true };

  CHECK(supervisor.send(simulation, open_route(second_route)));

  CHECK(course_end(simulation).y == Approx(30.0));
  CHECK_FALSE(supervisor.gate().pending().has_value());
}

TEST_CASE("An open route that starts away from the vehicle starts at the vehicle", "[supervisor]")
{
  auto simulation = f150_simulation();
  planning::Supervisor supervisor{ true };

  (void)supervisor.send(simulation, open_route({ { 20, 10 }, { 60, 10 } }));

  const auto& waypoints = simulation.guidance().mission()->course().waypoints();
  REQUIRE(waypoints.size() == 3);
  CHECK(waypoints.front().x == Approx(0.0));
  CHECK(waypoints.front().y == Approx(0.0));
}

TEST_CASE("The preview is the course that the vehicle drives when the route is approved", "[supervisor]")
{
  auto simulation = f150_simulation();
  planning::Supervisor supervisor{ false };
  (void)supervisor.send(simulation, open_route({ { 20, 10 }, { 60, 10 } }));
  const double previewed = supervisor.gate().pending()->course.path().length();

  (void)supervisor.approve(simulation);

  CHECK(simulation.guidance().mission()->course().path().length() == Approx(previewed));
}

TEST_CASE("An appended route waits at the gate, then joins the course", "[supervisor]")
{
  auto simulation = f150_simulation();
  planning::Supervisor supervisor{ true };
  (void)supervisor.send(simulation, open_route(first_route));
  supervisor.set_auto_approve(false);

  (void)supervisor.send(simulation, open_route({ { 100, 20 } }, planning::RouteMode::append));
  CHECK(course_end(simulation).x == Approx(60.0));
  (void)supervisor.approve(simulation);

  CHECK(course_end(simulation).x == Approx(100.0));
  CHECK(simulation.guidance().status().route == 2);
}

TEST_CASE("A route brings its limit on the shift to the vehicle", "[supervisor]")
{
  auto simulation = f150_simulation();
  planning::Supervisor supervisor{ true };
  auto route = open_route(first_route);
  route.most_offset = 1.5;
  (void)supervisor.send(simulation, route);
  CHECK(simulation.guidance().mission()->course().most_offset() == 1.5);
}

TEST_CASE("The preview of an append has the lower limit of the two routes", "[supervisor]")
{
  auto simulation = f150_simulation();
  planning::Supervisor supervisor{ true };
  auto route = open_route(first_route);
  route.most_offset = 1.5;
  (void)supervisor.send(simulation, route);
  supervisor.set_auto_approve(false);

  auto added = open_route({ { 90, 0 } }, planning::RouteMode::append);
  added.most_offset = 3.0;
  (void)supervisor.send(simulation, added);

  REQUIRE(supervisor.gate().pending().has_value());
  CHECK(supervisor.gate().pending()->course.most_offset() == 1.5);
}

TEST_CASE("The preview of a route that the vehicle cannot turn names the impasse before approval", "[supervisor]")
{
  auto simulation = f150_simulation();
  planning::Supervisor supervisor{ false };
  // A hairpin 3 m wide: tighter than the full lock of the F-150.
  (void)supervisor.send(simulation, open_route({ { 0, 0 }, { 30, 0 }, { 31.5, 1.5 }, { 30, 3 }, { 0, 3 } }));

  REQUIRE(supervisor.gate().pending().has_value());
  const auto& preview = *supervisor.gate().pending();
  REQUIRE(preview.impasse.has_value());
  CHECK(preview.impasse->kind == control::ImpasseKind::turn);
  CHECK(supervisor.last_preview().has_value());
}

namespace {
// The course of the vehicle has the speeds of a course that is built for its speed profile of now.
void check_own_speeds(const app::AckermannSimulation& simulation)
{
  const auto& course = simulation.guidance().mission()->course();
  CHECK(course.profile() == simulation.config().speed_profile);
  const control::Course own{ course.waypoints(), control::PathClosure::open, simulation.config().speed_profile };
  REQUIRE(course.speeds().size() == own.speeds().size());
  for (std::size_t i = 0; i < own.speeds().size(); ++i) { REQUIRE(course.speeds()[i] == Approx(own.speeds()[i])); }
}
}// namespace

TEST_CASE("The vehicle drives a planned route at the speeds of its own speed profile", "[supervisor]")
{
  auto settings = shipped::settings();
  settings.vehicle = "f150";
  settings.terrain = "cliffs";
  auto simulation =
    std::get<app::AckermannSimulation>(app::make_simulation(settings, { .x = 0.0, .y = 0.0, .yaw = 0.0 }));
  planning::Supervisor supervisor{ true };
  supervisor.set_map(planning::PlannerMap::build(app::planner_world(settings)));

  REQUIRE(supervisor.send(simulation, open_route({ { 0, 0 }, { 30, 0 } })));

  check_own_speeds(simulation);
}

TEST_CASE("A route that waits while the speed profile changes gets the speeds of the new profile", "[supervisor]")
{
  auto simulation = f150_simulation();
  planning::Supervisor supervisor{ false };
  (void)supervisor.send(simulation, open_route(second_route));
  auto config = simulation.config();
  config.speed_profile.cruise_speed = 2.0;
  simulation.set_config(config);

  REQUIRE(supervisor.approve(simulation));

  CHECK(std::ranges::max(simulation.guidance().mission()->course().speeds()) <= Approx(2.0));
  check_own_speeds(simulation);
}

TEST_CASE("A route of one place is refused", "[supervisor]")
{
  auto simulation = f150_simulation();
  planning::Supervisor supervisor{ true };

  CHECK_THROWS_AS(supervisor.send(simulation, open_route({ { 0, 0 }, { 0, 0 } })), std::invalid_argument);
}

namespace {
void drive_until(app::AckermannSimulation& simulation, double time)
{
  while (simulation.time() < time) { simulation.step(); }
}

// An F-150 on a curved route. It asks for an append and drives on for 3 s while the planner works.
struct AppendedOnTheMove
{
  AppendedOnTheMove()
  {
    simulation.follow_waypoints({ { 0, 0 }, { 40, 0 }, { 80, 30 }, { 120, 0 } }, control::PathClosure::open);
    simulation.set_gear(control::Gear::drive);
    drive_until(simulation, 10.0);
    const auto append = open_route({ { 160, 30 } }, planning::RouteMode::append);
    auto result = planning::RoutePlanner{}.plan(supervisor.request(simulation, append));
    planned_speeds = result.preview->course.speeds();
    drive_until(simulation, 13.0);
    taken = supervisor.take(simulation, std::move(result));
  }

  app::AckermannSimulation simulation{ f150_simulation() };
  planning::RouteSupervisor supervisor{ true };
  std::vector<double> planned_speeds;
  planning::Taken taken{};
};
}// namespace

TEST_CASE("A vehicle that drove on while the planner worked takes the planner's course, and stays on it", "[supervisor]")
{
  AppendedOnTheMove session;
  REQUIRE(session.taken == planning::Taken::applied);

  CHECK(session.simulation.guidance().mission()->course().speeds() == session.planned_speeds);
  drive_until(session.simulation, 14.0);
  CHECK(std::abs(session.simulation.guidance().mission()->lateral_error()) < 0.3);
}

TEST_CASE("A vehicle that took an append on the move logs each waypoint of both routes once", "[supervisor]")
{
  AppendedOnTheMove session;

  drive_until(session.simulation, 60.0);

  const auto& log = session.simulation.guidance().status().waypoint_log;
  REQUIRE(log.size() == 5);
  for (std::size_t i = 0; i < 4; ++i) {
    CHECK(log[i].route == 1);
    CHECK(log[i].index == i);
  }
  CHECK(log[4].route == 2);
  CHECK(log[4].record.within_tolerance);
}

TEST_CASE("An appended route on a closed course is refused", "[supervisor]")
{
  auto simulation = f150_simulation();
  planning::Supervisor supervisor{ true };
  (void)supervisor.send(simulation,
    { .waypoints = { { 0, 0 }, { 30, 0 }, { 30, 30 } }, .closure = control::PathClosure::closed, .mode = planning::RouteMode::replace });

  CHECK_THROWS_AS(supervisor.send(simulation, open_route({ { 50, 50 } }, planning::RouteMode::append)), std::invalid_argument);
}

TEST_CASE("The preview of a route to a waypoint on a cliff on the planner's map names the lethal ground",
  "[supervisor]")
{
  auto settings = shipped::settings();
  settings.vehicle = "f150";
  settings.terrain = "cliffs";
  for (auto& terrain : settings.terrains) { terrain.confidence = 1.0; }
  for (auto& surface : settings.surfaces) { surface.confidence = 1.0; }
  auto simulation =
    std::get<app::AckermannSimulation>(app::make_simulation(settings, { .x = 45.0, .y = 0.0, .yaw = -M_PI / 2.0 }));
  planning::Supervisor supervisor{ false };
  supervisor.set_map(planning::PlannerMap::build(app::planner_world(settings)));

  (void)supervisor.send(simulation, open_route({ { 45, 0 }, { 45, -25.5 } }));

  REQUIRE(supervisor.last_preview().has_value());
  const auto& preview = *supervisor.last_preview();
  REQUIRE(preview.impasse.has_value());
  CHECK(preview.impasse->kind == control::ImpasseKind::lethal_ground);
  CHECK(preview.cost.has_value());
}

namespace {
// An F-150 at the origin on the cliffs, with the terrain and the surface known with certainty, and a supervisor with
// the planner's map.
struct OnCertainCliffs
{
  app::AppSettings settings = [] {
    auto built = shipped::settings();
    built.vehicle = "f150";
    built.terrain = "cliffs";
    for (auto& terrain : built.terrains) { terrain.confidence = 1.0; }
    for (auto& surface : built.surfaces) { surface.confidence = 1.0; }
    return built;
  }();
  app::AckermannSimulation simulation =
    std::get<app::AckermannSimulation>(app::make_simulation(settings, { .x = 0.0, .y = 0.0, .yaw = 0.0 }));
  planning::Supervisor supervisor{ false };

  OnCertainCliffs() { supervisor.set_map(planning::PlannerMap::build(app::planner_world(settings))); }
};

// An F-150 at rest 25 m north of the cliff, on the shipped cliffs: no ground is certain, so no cell is lethal.
struct OnShippedCliffs
{
  app::AckermannSimulation simulation;
  planning::Supervisor supervisor;
};

auto on_shipped_cliffs() -> OnShippedCliffs
{
  auto settings = shipped::settings();
  settings.vehicle = "f150";
  settings.terrain = "cliffs";
  const control::VehicleState start{ .x = 45.0, .y = 0.0, .yaw = -std::numbers::pi / 2.0 };
  OnShippedCliffs session{ .simulation = std::get<app::AckermannSimulation>(app::make_simulation(settings, start)),
    .supervisor = planning::Supervisor{ true } };
  session.supervisor.set_map(planning::PlannerMap::build(app::planner_world(settings)));
  return session;
}

auto searched_count(const std::vector<control::Waypoint>& waypoints) -> std::size_t
{
  const auto count = std::ranges::count(waypoints, control::WaypointKind::searched, &control::Waypoint::kind);
  return static_cast<std::size_t>(count);
}
}// namespace

TEST_CASE("A route with a leg across lethal ground is previewed searched around it, and the vehicle drives that course",
  "[supervisor]")
{
  OnCertainCliffs session;

  (void)session.supervisor.send(session.simulation, open_route({ { 0, 0 }, { 30, -12 }, { 36, -22 }, { 65, -22 } }));
  REQUIRE(session.supervisor.approve(session.simulation));

  const auto& preview = *session.supervisor.last_preview();
  CHECK(preview.traversable());
  CHECK_FALSE(preview.shaped_legs.empty());
  CHECK(searched_count(session.simulation.guidance().mission()->course().waypoints()) > 0);
}

TEST_CASE("An appended route is searched from where it joins the course, and the vehicle drives the searched course",
  "[supervisor]")
{
  OnCertainCliffs session;
  session.supervisor.set_auto_approve(true);
  (void)session.supervisor.send(session.simulation, open_route({ { 0, 0 }, { 30, -12 } }));
  session.supervisor.set_auto_approve(false);

  (void)session.supervisor.send(session.simulation, open_route({ { 36, -22 }, { 65, -22 } }, planning::RouteMode::append));
  REQUIRE(session.supervisor.approve(session.simulation));

  const auto& preview = *session.supervisor.last_preview();
  CHECK(preview.traversable());
  CHECK_FALSE(preview.shaped_legs.empty());
  const auto& course = session.simulation.guidance().mission()->course().waypoints();
  CHECK(searched_count(course) > 0);
  CHECK(course.back().x == Approx(65.0));
}

TEST_CASE("When the guidance finds sensed lethal ground on its course, the supervisor sends the rest of the route "
          "searched around it, and the vehicle arrives",
  "[supervisor]")
{
  auto settings = shipped::settings();
  settings.vehicle = "f150";
  settings.terrain = "cliffs";
  forget_terrain(settings);
  settings.costmap.sensing.confidence = 1.0;
  auto simulation =
    std::get<app::AckermannSimulation>(app::make_simulation(settings, { .x = 0.0, .y = 0.0, .yaw = 0.0 }));
  planning::Supervisor supervisor{ true };
  supervisor.set_map(planning::PlannerMap::build(app::planner_world(settings)));
  (void)supervisor.send(simulation, open_route({ { 0, 0 }, { 30, -12 }, { 36, -22 }, { 65, -22 } }));
  simulation.set_gear(control::Gear::drive);

  bool replanned = false;
  while (not replanned and simulation.time() < 40.0) {
    simulation.step();
    replanned = supervisor.replan(simulation);
  }
  REQUIRE(replanned);
  const auto& preview = *supervisor.last_preview();
  CHECK(preview.traversable());
  CHECK_FALSE(preview.shaped_legs.empty());

  while (not simulation.guidance().status().arrived and simulation.time() < 120.0) {
    simulation.step();
    (void)supervisor.replan(simulation);
  }
  CHECK(simulation.guidance().status().arrived);
  CHECK(simulation.guidance().status().route == 2);
  CHECK(simulation.guidance().mission()->course().waypoints().back().x == Approx(65.0));
}

TEST_CASE("The rest of a route that is searched around a block keeps the limit on the shift", "[supervisor]")
{
  auto settings = shipped::settings();
  settings.vehicle = "f150";
  settings.terrain = "cliffs";
  forget_terrain(settings);
  settings.costmap.sensing.confidence = 1.0;
  auto simulation =
    std::get<app::AckermannSimulation>(app::make_simulation(settings, { .x = 0.0, .y = 0.0, .yaw = 0.0 }));
  planning::Supervisor supervisor{ true };
  supervisor.set_map(planning::PlannerMap::build(app::planner_world(settings)));
  auto route = open_route({ { 0, 0 }, { 30, -12 }, { 36, -22 }, { 65, -22 } });
  route.most_offset = 1.5;
  (void)supervisor.send(simulation, route);
  simulation.set_gear(control::Gear::drive);

  bool replanned = false;
  while (not replanned and simulation.time() < 40.0) {
    simulation.step();
    replanned = supervisor.replan(simulation);
  }
  REQUIRE(replanned);
  CHECK(supervisor.last_preview()->course.most_offset() == 1.5);
}

TEST_CASE("On the shipped cliffs, a route over the cliff sent to a vehicle at rest is searched around it, and the "
          "vehicle arrives",
  "[supervisor]")
{
  auto session = on_shipped_cliffs();

  (void)session.supervisor.send(session.simulation, open_route({ { 45, 0 }, { 45, -40 } }));
  session.simulation.set_gear(control::Gear::drive);

  const auto& preview = *session.supervisor.last_preview();
  CHECK(preview.traversable());
  CHECK_FALSE(preview.shaped_legs.empty());
  while (not session.simulation.guidance().status().arrived and session.simulation.time() < 120.0) {
    session.simulation.step();
  }
  CHECK(session.simulation.guidance().status().arrived);
}

TEST_CASE("When the vehicle holds at an impasse, the supervisor sends the rest of the route searched around it",
  "[supervisor]")
{
  auto session = on_shipped_cliffs();
  // The route goes to the vehicle with no search.
  session.simulation.follow_waypoints({ { 45, 0 }, { 45, -40 } }, control::PathClosure::open);
  session.simulation.set_gear(control::Gear::drive);

  bool replanned = false;
  while (not replanned and session.simulation.time() < 60.0) {
    session.simulation.step();
    replanned = session.supervisor.replan(session.simulation);
  }

  REQUIRE(replanned);
  CHECK_FALSE(session.simulation.guidance().status().blocked.has_value());
  CHECK(session.supervisor.last_preview()->traversable());
  CHECK(session.supervisor.replans() == 1);
}

TEST_CASE("When the vehicle holds and search finds no way around, the supervisor sends no route", "[supervisor]")
{
  auto session = on_shipped_cliffs();
  // The route ends on the wall.
  session.simulation.follow_waypoints({ { 45, 0 }, { 45, -25.5 } }, control::PathClosure::open);
  session.simulation.set_gear(control::Gear::drive);

  while (session.simulation.time() < 60.0) {
    session.simulation.step();
    CHECK_FALSE(session.supervisor.replan(session.simulation));
  }

  CHECK_FALSE(session.simulation.guidance().status().impasse_reports.empty());
  CHECK(session.supervisor.replans() == 0);
}

TEST_CASE("When the vehicle holds again where a replan did not move it, the supervisor sends no other route",
  "[supervisor]")
{
  auto session = on_shipped_cliffs();
  const std::vector<control::Waypoint> over_the_cliff{ { 45, 0 }, { 45, -40 } };
  session.simulation.follow_waypoints(over_the_cliff, control::PathClosure::open);
  session.simulation.set_gear(control::Gear::drive);
  while (session.supervisor.replans() == 0 and session.simulation.time() < 60.0) {
    session.simulation.step();
    (void)session.supervisor.replan(session.simulation);
  }
  REQUIRE(session.supervisor.replans() == 1);

  // The vehicle gets the impassable route again, so it holds at the same place.
  session.simulation.follow_waypoints(over_the_cliff, control::PathClosure::open);
  const double replanned_at = session.simulation.time();
  while (session.simulation.time() < replanned_at + 20.0) {
    session.simulation.step();
    (void)session.supervisor.replan(session.simulation);
  }

  CHECK_FALSE(session.simulation.guidance().status().impasse_reports.empty());
  CHECK(session.supervisor.replans() == 1);
}

TEST_CASE("A replan on a closed course starts at the vehicle, and the vehicle drives the whole loop", "[supervisor]")
{
  // Only the vehicle senses the cliff. The long leg of the loop is a lane so near the wall that the outline covers it.
  // The block comes when the vehicle is on that leg, past its first waypoint.
  auto settings = shipped::settings();
  settings.vehicle = "f150";
  settings.terrain = "cliffs";
  forget_terrain(settings);
  settings.costmap.sensing.confidence = 1.0;
  const control::VehicleState start{ .x = -44.0, .y = -24.0, .yaw = 0.0 };
  auto simulation = std::get<app::AckermannSimulation>(app::make_simulation(settings, start));
  planning::Supervisor supervisor{ true };
  supervisor.set_map(planning::PlannerMap::build(app::planner_world(settings)));
  // Three waypoints at each end of the lane keep the spline straight along it.
  const std::vector<control::Waypoint> loop{ { -44, -24 }, { -40, -24 }, { -36, -24 }, { 96, -24 }, { 100, -24 },
    { 104, -24 }, { 114, -12 }, { 104, 0 }, { -40, 0 }, { -49, -12 } };
  simulation.follow_waypoints(loop, control::PathClosure::closed);
  simulation.set_gear(control::Gear::drive);

  bool replanned = false;
  while (not replanned and simulation.time() < 60.0) {
    simulation.step();
    replanned = supervisor.replan(simulation);
  }
  REQUIRE(replanned);
  CHECK(supervisor.last_preview()->traversable());
  // The vehicle drives on to the place where the way around starts.
  while (simulation.guidance().status().route < 2 and simulation.time() < 80.0) {
    simulation.step();
    (void)supervisor.replan(simulation);
  }
  const auto& course = simulation.guidance().mission()->course();
  const auto vehicle = app::vehicle_of(simulation).state();
  REQUIRE(vehicle.x > -30.0);
  CHECK(course.path().is_closed());
  CHECK(std::hypot(course.waypoints().front().x - vehicle.x, course.waypoints().front().y - vehicle.y) < 1.7);
  CHECK(std::abs(std::remainder(course.path().sample(0.0).yaw - vehicle.yaw, 2.0 * std::numbers::pi)) < 0.15);

  while (simulation.guidance().status().laps < 1 and simulation.time() < 200.0) {
    simulation.step();
    (void)supervisor.replan(simulation);
  }
  CHECK(simulation.guidance().status().laps == 1);
  CHECK(supervisor.replans() == 1);
  // The place where the vehicle joined the loop is not a waypoint of the operator.
  const auto& log = simulation.guidance().status().waypoint_log;
  CHECK(std::ranges::none_of(log, [](const auto& entry) { return entry.route == 2 and entry.index >= 10; }));
}

TEST_CASE("An emergency stop just after a route that starts beside the vehicle does not speed the vehicle up",
  "[supervisor]")
{
  auto simulation = f150_simulation();
  simulation.follow_waypoints({ { 0, 0 }, { 100, 0 } }, control::PathClosure::open);
  simulation.set_gear(control::Gear::drive);
  while (simulation.measured_state().speed < 1.5) { simulation.step(); }

  simulation.follow_waypoints({ { 0, 8 }, { 100, 8 } }, control::PathClosure::open);
  simulation.emergency_stop();
  const double speed_at_stop = app::vehicle_of(simulation).state().speed;
  double highest = 0.0;
  const double end = simulation.time() + 6.0;
  while (simulation.time() < end) {
    simulation.step();
    highest = std::max(highest, app::vehicle_of(simulation).state().speed);
  }

  // The drive takes a moment to swing to the brakes.
  CHECK(highest <= speed_at_stop + 0.6);
  CHECK(app::vehicle_of(simulation).state().speed < 0.05);
}
