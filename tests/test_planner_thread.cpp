#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <chrono>
#include <cmath>
#include <memory>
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

auto open_route(std::vector<control::Waypoint> waypoints) -> planning::RouteRequest
{
  return { .waypoints = std::move(waypoints), .closure = control::PathClosure::open, .mode = planning::RouteMode::replace };
}

auto answer_of(planning::PlannerThread& planner, std::chrono::seconds limit = 60s) -> std::optional<planning::PlanResult>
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
  planning::RouteSupervisor routes{ true };
  planning::PlannerThread planner;
  planner.set_world(app::planner_world(settings));

  planner.submit(routes.request(simulation, open_route(through_the_pond)));
  CHECK(routes.planning());
  auto result = answer_of(planner);
  REQUIRE(result.has_value());

  CHECK(routes.take(simulation, std::move(*result)) == planning::Taken::applied);
  CHECK_FALSE(routes.planning());
  CHECK_FALSE(routes.last_preview()->shaped_legs.empty());
  CHECK(simulation.guidance().status().route == 1);
}

TEST_CASE("The planner's thread answers only the newest request", "[planner_thread]")
{
  const auto settings = with_pond(f150_on("flat"));
  const auto simulation = simulation_at(settings, {});
  planning::RouteSupervisor routes{ true };
  planning::PlannerThread planner;
  planner.set_world(app::planner_world(settings));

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
  planning::RouteSupervisor routes{ true };
  planning::PlannerThread planner;
  planner.set_world(app::planner_world(settings));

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
  planning::RouteSupervisor routes{ true };
  planning::PlannerThread planner;
  planner.set_world(app::planner_world(dry));

  planner.submit(routes.request(simulation, open_route(through_the_pond)));
  planner.set_world(app::planner_world(with_pond(dry)));

  const auto result = answer_of(planner);
  REQUIRE(result.has_value());
  REQUIRE(result->preview.has_value());
  CHECK_FALSE(result->preview->shaped_legs.empty());
}

TEST_CASE("The planner stops a search that nobody waits for", "[planner_thread]")
{
  planning::RoutePlanner planner;
  planner.set_map(planning::PlannerMap::build(app::planner_world(with_pond(f150_on("flat")))));
  const auto simulation = simulation_at(f150_on("flat"), {});
  planning::RouteSupervisor routes{ true };

  const auto result = planner.plan(routes.request(simulation, open_route(through_the_pond)), [] { return true; });

  REQUIRE(result.preview.has_value());
  CHECK(result.preview->shaped_legs.empty());
}

TEST_CASE("The supervisor drops an answer that comes after the plans were cleared", "[planner_thread]")
{
  auto simulation = simulation_at(f150_on("flat"), {});
  planning::RouteSupervisor routes{ true };
  const planning::RoutePlanner planner;
  auto late = planner.plan(routes.request(simulation, open_route({ { 0, 0 }, { 40, 0 } })));

  routes.clear_pending();

  CHECK(routes.take(simulation, std::move(late)) == planning::Taken::dropped);
  CHECK_FALSE(simulation.guidance().mission());
}

TEST_CASE("With no answer from the planner, a vehicle stops short of a zone on its course and holds", "[planner_thread]")
{
  const auto settings = with_pond(f150_on("flat"));
  auto simulation = simulation_at(settings, {});
  planning::RouteSupervisor routes{ true };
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
  planning::RouteSupervisor routes{ true };
  planning::RoutePlanner planner;
  planner.set_map(planning::PlannerMap::build(app::planner_world(settings)));
  simulation.follow_waypoints(through_the_pond, control::PathClosure::open);
  simulation.set_gear(control::Gear::drive);
  std::optional<planning::PlanRequest> request;
  while (not request and simulation.time() < 40.0) {
    simulation.step();
    request = routes.replan_request(simulation);
  }
  REQUIRE(request.has_value());

  simulation.command_heading_speed({ .heading = 1.5, .speed = 1.0 });

  CHECK(routes.take(simulation, planner.plan(std::move(*request))) == planning::Taken::dropped);
  CHECK_FALSE(simulation.guidance().mission());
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
      planning::RouteSupervisor routes{ true };
      planning::RoutePlanner planner;
      planner.set_map(planning::PlannerMap::build(app::planner_world(settings)));
      app::apply_settings(simulation, settings);
      simulation.follow_waypoints(through_the_pond, control::PathClosure::open);
      simulation.set_gear(control::Gear::drive);
      LateAnswer outcome;
      std::optional<planning::PlanResult> result;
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
  planning::Supervisor supervisor{ true };
  supervisor.set_map(planning::PlannerMap::build(app::planner_world(settings)));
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

TEST_CASE("An answer that waits when the zones change is planned again with the new zones", "[planner_thread]")
{
  const auto open_ground = f150_on("flat");
  const auto simulation = simulation_at(open_ground, {});
  planning::RouteSupervisor routes{ true };
  planning::PlannerThread planner;
  planner.set_world(app::planner_world(open_ground));
  planner.submit(routes.request(simulation, open_route(through_the_pond)));
  std::this_thread::sleep_for(2s);

  planner.change_zones(app::planner_world(with_pond(open_ground)));

  const auto result = answer_of(planner);
  REQUIRE(result.has_value());
  REQUIRE(result->preview.has_value());
  CHECK_FALSE(result->preview->shaped_legs.empty());
}

TEST_CASE("The planner keeps the ground that the vehicle sensed when the zones change", "[planner_thread]")
{
  const auto settings = f150_on("flat");
  const auto simulation = simulation_at(settings, {});
  planning::RouteSupervisor routes{ true };
  planning::RoutePlanner planner;
  planner.set_map(planning::PlannerMap::build(app::planner_world(settings)));
  std::vector<costmap::Point> wall;
  for (double y = -6.0; y <= 6.0; y += 0.1) { wall.push_back({ .x = 45.0, .y = y }); }
  planner.add_sensed(wall);

  planner.change_zones(planning::PlannerMap::build(app::planner_world(settings)));
  CHECK_FALSE(planner.plan(routes.request(simulation, open_route(through_the_pond))).preview->shaped_legs.empty());

  planner.set_map(planning::PlannerMap::build(app::planner_world(settings)));
  CHECK(planner.plan(routes.request(simulation, open_route(through_the_pond))).preview->shaped_legs.empty());
}

TEST_CASE("A route that waits for approval gets a new verdict when the zones change", "[planner_thread]")
{
  auto settings = f150_on("flat");
  auto simulation = simulation_at(settings, {});
  planning::Supervisor supervisor{ false };
  supervisor.set_map(planning::PlannerMap::build(app::planner_world(settings)));
  (void)supervisor.send(simulation, open_route(through_the_pond));
  REQUIRE(supervisor.gate().pending()->shaped_legs.empty());

  settings = with_pond(settings);
  app::install_zones(simulation, settings);
  supervisor.change_zones(simulation, planning::PlannerMap::build(app::planner_world(settings)));

  REQUIRE(supervisor.gate().pending().has_value());
  CHECK_FALSE(supervisor.gate().pending()->shaped_legs.empty());
}

namespace {
// A vehicle at rest at `start` with the pond of with_pond around it or near it, and a supervisor that asks for approval.
struct NearThePond
{
  app::AppSettings settings{ with_pond(f150_on("flat")) };
  app::AckermannSimulation simulation;
  planning::Supervisor supervisor{ false };

  explicit NearThePond(const control::VehicleState& start) : simulation{ simulation_at(settings, start) }
  {
    app::apply_settings(simulation, settings);
    supervisor.set_map(planning::PlannerMap::build(app::planner_world(settings)));
    simulation.set_gear(control::Gear::drive);
  }

  void run(double seconds)
  {
    const double end = simulation.time() + seconds;
    while (simulation.time() < end) {
      simulation.step();
      (void)supervisor.replan(simulation);
    }
  }

  [[nodiscard]] auto way_out_waits() const -> bool
  {
    return supervisor.gate().pending() and supervisor.gate().pending()->leaves_zone;
  }
};
}// namespace

TEST_CASE("The planner proposes a way out to a vehicle that stands in a keep-out zone", "[way_out]")
{
  NearThePond session{ { .x = 45.0, .y = 0.0 } };
  session.run(0.5);

  REQUIRE(session.way_out_waits());
  const auto& way = *session.supervisor.gate().pending();
  CHECK(way.traversable());
  const auto end = way.course.waypoints().back();
  CHECK(costmap::clearance(app::active_zones(session.settings), { end.x, end.y }) > 1.0);

  REQUIRE(session.supervisor.approve(session.simulation));
  session.run(30.0);
  CHECK(session.simulation.guidance().status().arrived);
  CHECK_FALSE(session.simulation.guidance().status().zone_breach.has_value());
}

TEST_CASE("The planner proposes a way back to a vehicle that stands outside the keep-in zone", "[way_out]")
{
  NearThePond session{ { .x = -8.0, .y = 0.0 } };
  app::declare_zones(session.settings, { { "yard", costmap::ZoneKind::keep_in, { { 0, -30 }, { 60, -30 }, { 60, 30 }, { 0, 30 } } } });
  app::install_zones(session.simulation, session.settings);
  session.supervisor.change_zones(session.simulation, planning::PlannerMap::build(app::planner_world(session.settings)));
  session.run(0.5);

  REQUIRE(session.way_out_waits());
  REQUIRE(session.supervisor.approve(session.simulation));
  session.run(30.0);
  CHECK(session.simulation.guidance().status().arrived);
  CHECK_FALSE(session.simulation.guidance().status().zone_breach.has_value());
}

TEST_CASE("A way out that the operator rejects is not proposed again at the same place", "[way_out]")
{
  NearThePond session{ { .x = 45.0, .y = 0.0 } };
  session.run(0.5);
  REQUIRE(session.way_out_waits());

  (void)session.supervisor.reject();
  session.run(3.0);

  CHECK_FALSE(session.supervisor.gate().pending().has_value());
}

TEST_CASE("The way out that waits is dropped when the operator nudges the vehicle out", "[way_out]")
{
  NearThePond session{ { .x = 45.0, .y = 0.0 } };
  session.run(0.5);
  REQUIRE(session.way_out_waits());

  session.simulation.command_heading_speed({ .heading = 0.0, .speed = 1.0 });
  session.run(12.0);

  CHECK_FALSE(session.simulation.guidance().status().zone_breach.has_value());
  CHECK_FALSE(session.supervisor.gate().pending().has_value());
}

TEST_CASE("A route of the operator that drives out of the zone gets no other way out", "[way_out]")
{
  NearThePond session{ { .x = 45.0, .y = 0.0 } };
  session.supervisor.set_auto_approve(true);
  (void)session.supervisor.send(session.simulation, open_route({ { 45, 0 }, { 80, 0 } }));
  session.run(30.0);

  CHECK(session.simulation.guidance().status().arrived);
  CHECK(session.simulation.guidance().status().route == 1);
}

TEST_CASE("A vehicle that no way leads out of the zone gets no proposal but the reason", "[way_out]")
{
  auto settings = with_pond(f150_on("flat"));
  const auto simulation = simulation_at(settings, { .x = 45.0, .y = 0.0 });
  planning::RoutePlanner planner;
  planner.set_map(planning::PlannerMap::build(app::planner_world(settings)));
  std::vector<costmap::Point> wall;
  for (double along = -4.0; along <= 4.0; along += 0.1) {
    wall.insert(wall.end(), { { 45 + along, -4 }, { 45 + along, 4 }, { 41, along }, { 49, along } });
  }
  planner.add_sensed(wall);

  const auto result = planner.plan({ .id = 1,
    .reason = planning::PlanReason::zone_breach,
    .route = {},
    .drawn = {},
    .profile = simulation.config().speed_profile,
    .vehicle = simulation.measured_state(),
    .vehicle_route = 0,
    .learned = {},
    .sensed_lethal = {} });

  CHECK_FALSE(result.preview.has_value());
  CHECK_FALSE(result.error.empty());
}

TEST_CASE("The planner proposes a way out when the operator's route ends in the zone", "[way_out]")
{
  NearThePond session{ { .x = 45.0, .y = 0.0 } };
  session.simulation.follow_waypoints({ { 45, 0 }, { 48, 0 } }, control::PathClosure::open);
  session.run(1.0);

  CHECK(session.simulation.guidance().status().held_short);
  CHECK(session.way_out_waits());
}

namespace {
// Slides that read grip multiplier `grip` over the band from x = `from_x` to `to_x`, across the whole planner map.
auto slick_band(double from_x, double to_x, double grip) -> std::vector<costmap::GroundReading>
{
  std::vector<costmap::GroundReading> readings;
  std::uint64_t sequence = 1;
  for (double y = -50.0; y <= 100.0; y += 2.0) {
    sequence += 2;
    for (double x = from_x; x <= to_x; x += 0.5) {
      readings.push_back({ .sequence = sequence++,
        .pose = { .x = x, .y = y, .yaw = 0.0 },
        .position_tolerance = 0.05,
        .property = costmap::GroundProperty::grip,
        .value = grip,
        .tolerance = 0.02,
        .least = false });
    }
  }
  return readings;
}
}// namespace

TEST_CASE("Ice that the vehicle learned makes a route expensive for the planner, not impassable",
  "[planner_thread][learned]")
{
  const auto settings = f150_on("incline");
  auto simulation = simulation_at(settings, {});
  planning::RouteSupervisor routes{ false };
  planning::RoutePlanner planner;
  planner.set_map(planning::PlannerMap::build(app::planner_world(settings)));
  const auto request = routes.request(simulation, open_route({ { 0, 0 }, { 60, 0 } }));
  const auto before = planner.plan(request).preview;
  REQUIRE(before->traversable());

  CHECK(planner.add_readings(slick_band(10.0, 60.0, 0.02)));

  const auto preview = planner.plan(request).preview;
  REQUIRE(preview.has_value());
  CHECK(preview->traversable());
  CHECK(preview->cost->mean > before->cost->mean + 50.0);
}

TEST_CASE("The planner keeps the ground that the vehicle learned when the zones change", "[planner_thread][learned]")
{
  const auto settings = f150_on("incline");
  auto simulation = simulation_at(settings, {});
  planning::RouteSupervisor routes{ false };
  planning::RoutePlanner planner;
  planner.set_map(planning::PlannerMap::build(app::planner_world(settings)));
  CHECK(planner.add_readings(slick_band(20.0, 30.0, 0.05)));

  planner.change_zones(planning::PlannerMap::build(app::planner_world(settings)));

  CHECK(planner.map()->ground().at(25.0, 0.0).grip.value < 0.2);
}

TEST_CASE("The planner drops the ground that the vehicle learned in a new world", "[planner_thread][learned]")
{
  const auto settings = f150_on("incline");
  planning::RoutePlanner planner;
  planner.set_map(planning::PlannerMap::build(app::planner_world(settings)));
  CHECK(planner.add_readings(slick_band(20.0, 30.0, 0.05)));

  planner.set_map(planning::PlannerMap::build(app::planner_world(settings)));

  CHECK(planner.map()->ground().at(25.0, 0.0).grip.value == Approx(1.0));
}

TEST_CASE("The planner's thread puts the vehicle's ground readings on its map", "[planner_thread][learned]")
{
  planning::PlannerThread planner;
  planner.set_world(app::planner_world(f150_on("incline")));
  const int built = [&] {
    const auto end = std::chrono::steady_clock::now() + 30s;
    while (planner.map_version() == 0 and std::chrono::steady_clock::now() < end) { std::this_thread::sleep_for(1ms); }
    return planner.map_version();
  }();
  REQUIRE(built > 0);

  planner.add_readings(slick_band(20.0, 22.0, 0.05));

  const auto end = std::chrono::steady_clock::now() + 30s;
  while (planner.map_version() == built and std::chrono::steady_clock::now() < end) { std::this_thread::sleep_for(1ms); }
  CHECK(planner.read_map([](const std::optional<planning::PlannerMap>& map, int) {
    return map->ground().at(21.0, 0.0).grip.value;
  }) < 0.2);
}

TEST_CASE("The planner's thread covers a route past the first area before it answers", "[planner_thread][area]")
{
  const auto settings = f150_on("flat");
  const auto simulation = simulation_at(settings, {});
  planning::RouteSupervisor routes{ true };
  planning::PlannerThread planner;
  planner.set_world(app::planner_world(settings));

  planner.submit(routes.request(simulation, open_route({ { 0, 0 }, { 300, 0 } })));

  REQUIRE(answer_of(planner).has_value());
  CHECK(planner.read_map([](const auto& map, int) { return map->costmap().at(300.0, 0.0).has_value(); }));
}

TEST_CASE("The planner's thread finds a way around a zone past the first area", "[planner_thread][area]")
{
  auto settings = f150_on("flat");
  app::declare_zones(
    settings, { { "pond", costmap::ZoneKind::keep_out, { { 240, -6 }, { 250, -6 }, { 250, 6 }, { 240, 6 } } } });
  const auto simulation = simulation_at(settings, {});
  planning::RouteSupervisor routes{ true };
  planning::PlannerThread planner;
  planner.set_world(app::planner_world(settings));

  planner.submit(routes.request(simulation, open_route({ { 0, 0 }, { 300, 0 } })));

  const auto result = answer_of(planner);
  REQUIRE(result.has_value());
  REQUIRE(result->preview.has_value());
  CHECK(result->preview->traversable());
  CHECK_FALSE(result->preview->shaped_legs.empty());
}

TEST_CASE("The planner's thread covers the ground around the vehicle that it follows", "[planner_thread][area]")
{
  planning::PlannerThread planner;
  planner.set_world(app::planner_world(f150_on("flat")));
  const auto covers = [&] {
    return planner.read_map([](const auto& map, int) { return map and map->costmap().at(400.0, 0.0).has_value(); });
  };

  planner.follow({ .x = 400.0, .y = 0.0 });

  const auto end = std::chrono::steady_clock::now() + 30s;
  while (not covers() and std::chrono::steady_clock::now() < end) { std::this_thread::sleep_for(5ms); }
  CHECK(covers());
}

namespace {
// Whether the planner's map covers the end of a route past the first area, before and after `change`.
template<typename Change> auto covers_route_after(Change change) -> bool
{
  const auto settings = f150_on("flat");
  const auto simulation = simulation_at(settings, {});
  planning::RouteSupervisor routes{ true };
  planning::PlannerThread planner;
  planner.set_world(app::planner_world(settings));
  const auto covers_end = [&] {
    return planner.read_map([](const auto& map, int) { return map and map->costmap().at(300.0, 0.0).has_value(); });
  };
  planner.submit(routes.request(simulation, open_route({ { 0, 0 }, { 300, 0 } })));
  REQUIRE(answer_of(planner).has_value());
  REQUIRE(covers_end());
  const int before = planner.map_version();

  change(planner, settings);

  const auto end = std::chrono::steady_clock::now() + 30s;
  while (planner.map_version() == before and std::chrono::steady_clock::now() < end) {
    std::this_thread::sleep_for(5ms);
  }
  REQUIRE(planner.map_version() > before);
  return covers_end();
}
}// namespace

TEST_CASE("The planner's thread keeps the area of its map when the zones change", "[planner_thread][area]")
{
  CHECK(covers_route_after([](auto& planner, const auto& settings) { planner.change_zones(app::planner_world(with_pond(settings))); }));
}

TEST_CASE("The planner's thread keeps the area of its map when the surface changes", "[planner_thread][area]")
{
  CHECK(covers_route_after([](auto& planner, auto settings) {
    settings.surface = "ice";
    planner.set_world(app::planner_world(settings));
  }));
}

TEST_CASE("The planner's thread starts with the first area again at another place", "[planner_thread][area]")
{
  CHECK_FALSE(covers_route_after([](auto& planner, const auto& settings) { planner.move_to(app::planner_world(settings)); }));
}

TEST_CASE("A move to another place counts when a change of the world follows at once", "[planner_thread][area]")
{
  CHECK_FALSE(covers_route_after([](auto& planner, const auto& settings) {
    planner.move_to(app::planner_world(settings));
    planner.set_world(app::planner_world(settings));
    std::this_thread::sleep_for(500ms);
  }));
}

TEST_CASE("The planner's map covers the curve of a long course and not only the lines between its waypoints",
  "[planner_thread][area]")
{
  const auto settings = f150_on("flat");
  const auto simulation = simulation_at(settings, {});
  planning::RouteSupervisor routes{ true };
  planning::PlannerThread planner;
  planner.set_world(app::planner_world(settings));

  planner.submit(routes.request(simulation, open_route({ { 0, 0 }, { 1500, 900 }, { 2500, -200 } })));

  const auto result = answer_of(planner);
  REQUIRE(result.has_value());
  REQUIRE(result->preview.has_value());
  REQUIRE(result->preview->cost.has_value());
  CHECK(result->preview->cost->highest < 64.0);
}

namespace {
auto ground_of(planning::PlannerThread& planner, std::chrono::milliseconds limit)
  -> std::shared_ptr<const costmap::GroundSnapshot>
{
  const auto end = std::chrono::steady_clock::now() + limit;
  while (std::chrono::steady_clock::now() < end) {
    if (auto ground = planner.take_ground()) { return ground; }
    std::this_thread::sleep_for(1ms);
  }
  return nullptr;
}
}// namespace

TEST_CASE("The planner's thread sends the ground around the vehicle at the start, after 50 m and after a new world",
  "[planner_thread][local_map]")
{
  const auto settings = f150_on("flat");
  planning::PlannerThread planner;
  planner.set_world(app::planner_world(settings));

  planner.follow({});
  const auto first = ground_of(planner, 60s);
  REQUIRE(first);
  CHECK(first->area.cell_at(99.0, 99.0).has_value());

  planner.follow({ .x = 40.0, .y = 0.0 });
  CHECK_FALSE(ground_of(planner, 300ms));

  planner.follow({ .x = 60.0, .y = 0.0 });
  const auto second = ground_of(planner, 60s);
  REQUIRE(second);
  CHECK(second->area.cell_at(155.0, 0.0).has_value());

  planner.set_world(app::planner_world(settings));
  planner.follow({ .x = 60.0, .y = 0.0 });
  CHECK(ground_of(planner, 60s));
}

TEST_CASE("Without sensing, the local map of a vehicle that drives a mission has the ground of the planner's map",
  "[planner_thread][local_map]")
{
  auto settings = f150_on("incline");
  settings.surface = "ice_patches";
  settings.map_surface = "dry";
  settings.costmap.sensing.enabled = false;
  auto simulation = simulation_at(settings, {});
  planning::Supervisor supervisor{ true };
  supervisor.set_map(planning::PlannerMap::build(app::planner_world(settings)));
  REQUIRE(simulation.guidance().local_costmap()->at(5.0, 5.0)->confidence == 0.0);

  simulation.step();
  (void)supervisor.replan(simulation);

  CHECK(simulation.guidance().local_costmap()->at(5.0, 5.0)->confidence == Approx(0.6));
}
