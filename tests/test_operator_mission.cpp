#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <variant>

#include <nlohmann/json.hpp>

#include "app/app_settings.hpp"
#include "app/operator_mission.hpp"
#include "planning/planner_map.hpp"
#include "shipped_vehicles.hpp"

using nlohmann::json;

namespace {
auto f150_simulation() -> app::AckermannSimulation
{
  auto settings = shipped::settings();
  settings.vehicle = "f150";
  auto simulation = std::get<app::AckermannSimulation>(app::make_simulation(settings, { .x = 0.0, .y = 0.0, .yaw = 0.0 }));
  simulation.set_gear(control::Gear::park);
  return simulation;
}

auto steps_of(const char* text) -> std::vector<app::MissionStep>
{
  auto steps = app::parse_operator_mission(json::parse(text));
  REQUIRE(steps.has_value());
  return *steps;
}

auto runner_for(const char* text) -> app::OperatorMissionRunner
{
  return app::OperatorMissionRunner{ steps_of(text), control::MapFrame{ shipped::settings().datum } };
}

// Runs the mission until it ends or `seconds` pass, then stops it.
void run_mission(app::OperatorMissionRunner& runner, app::AckermannSimulation& simulation, double seconds)
{
  while (not runner.finished() and simulation.time() < seconds) {
    runner.advance(simulation);
    if (not runner.finished()) { simulation.step(); }
  }
  runner.stop(simulation.time());
}
}// namespace

TEST_CASE("A mission file gives one step for each entry, in order", "[operator_mission]")
{
  const auto steps = steps_of(R"({ "steps": [
    { "gear": "drive" },
    { "waypoints": [[0, 0], { "point": [30, 0], "kind": "suggested" }, [60, 0]], "mode": "append" },
    { "wait": "arrived" },
    { "wait_s": 3 },
    { "auto_approve": false },
    { "approve": true },
    { "expect_verdict": "impassable" } ] })");

  REQUIRE(steps.size() == 7);
  CHECK(std::get<app::GearStep>(steps[0]).gear == control::Gear::drive);
  const auto& route = std::get<app::RouteStep>(steps[1]);
  CHECK(route.mode == planning::RouteMode::append);
  CHECK(route.request.map_points.size() == 3);
  CHECK(route.request.kinds[1] == control::WaypointKind::suggested);
  CHECK(std::get<app::WaitStep>(steps[2]).event == app::MissionEvent::arrived);
  CHECK(std::get<app::WaitSecondsStep>(steps[3]).seconds == 3.0);
  CHECK_FALSE(std::get<app::AutoApproveStep>(steps[4]).auto_approve);
  CHECK(std::get<app::ApproveStep>(steps[5]).approve);
  CHECK_FALSE(std::get<app::ExpectVerdictStep>(steps[6]).traversable);
}

TEST_CASE("A mission step that names no known step is refused with its number", "[operator_mission]")
{
  const auto steps = app::parse_operator_mission(json::parse(R"({ "steps": [ { "gear": "park" }, { "fly": true } ] })"));

  REQUIRE_FALSE(steps.has_value());
  CHECK(steps.error().starts_with("step 2:"));
}

TEST_CASE("A mission step with a value that the step does not take is refused", "[operator_mission]")
{
  CHECK_FALSE(app::parse_operator_mission(json::parse(R"({ "steps": [ { "gear": "reverse" } ] })")).has_value());
  CHECK_FALSE(app::parse_operator_mission(json::parse(R"({ "steps": [ { "wait": "lunch" } ] })")).has_value());
  CHECK_FALSE(app::parse_operator_mission(json::parse(R"({ "steps": [ { "wait_s": -1 } ] })")).has_value());
  CHECK_FALSE(
    app::parse_operator_mission(json::parse(R"({ "steps": [ { "waypoints": [[0, 0], [9, 0]], "mode": "insert" } ] })"))
      .has_value());
  CHECK_FALSE(app::parse_operator_mission(json::parse(R"({ "steps": [ { "approve": "yes" } ] })")).has_value());
}

TEST_CASE("A mission that drives a route, arrives and parks passes, with each step's time", "[operator_mission]")
{
  auto simulation = f150_simulation();
  auto runner = runner_for(R"({ "steps": [
    { "gear": "drive" },
    { "waypoints": [[0, 0], [40, 0]] },
    { "wait": "arrived" },
    { "gear": "park" },
    { "wait": "parked" } ] })");

  run_mission(runner, simulation, 60.0);

  CHECK(runner.passed());
  REQUIRE(runner.outcomes().size() == 5);
  CHECK(runner.outcomes()[2].ended > 5.0);
  CHECK(runner.outcomes()[4].ended > runner.outcomes()[3].ended);
  CHECK(simulation.guidance().status().parked);
}

TEST_CASE("A wait that does not end before the run stops fails the mission", "[operator_mission]")
{
  auto simulation = f150_simulation();
  auto runner = runner_for(R"({ "steps": [ { "waypoints": [[0, 0], [40, 0]] }, { "wait": "arrived" } ] })");

  run_mission(runner, simulation, 10.0);

  CHECK_FALSE(runner.passed());
  REQUIRE(runner.outcomes().size() == 2);
  CHECK_FALSE(runner.outcomes()[1].met);
}

TEST_CASE("A wait for a few seconds ends after them", "[operator_mission]")
{
  auto simulation = f150_simulation();
  auto runner = runner_for(R"({ "steps": [ { "wait_s": 2.5 } ] })");

  run_mission(runner, simulation, 10.0);

  CHECK(runner.passed());
  CHECK(runner.outcomes()[0].ended == Catch::Approx(2.5).margin(0.01));
}

TEST_CASE("With auto-approve off, a rejected route leaves the vehicle on its course and an approved one replaces it",
  "[operator_mission]")
{
  auto simulation = f150_simulation();
  auto runner = runner_for(R"({ "steps": [
    { "gear": "drive" },
    { "waypoints": [[0, 0], [60, 0]] },
    { "auto_approve": false },
    { "waypoints": [[0, 0], [30, 2], [31, 6], [28, 9]] },
    { "wait": "pending" },
    { "expect_verdict": "impassable" },
    { "approve": false },
    { "waypoints": [[0, 0], [40, 30]] },
    { "expect_verdict": "traversable" },
    { "approve": true } ] })");

  run_mission(runner, simulation, 5.0);

  CHECK(runner.passed());
  const auto end = simulation.guidance().mission()->course().waypoints().back();
  CHECK((end.x == 40.0 and end.y == 30.0));
  CHECK(simulation.guidance().status().route == 2);
}

TEST_CASE("An approve step with no pending route fails", "[operator_mission]")
{
  auto simulation = f150_simulation();
  auto runner = runner_for(R"({ "steps": [ { "approve": true } ] })");

  run_mission(runner, simulation, 1.0);

  CHECK_FALSE(runner.passed());
  CHECK(runner.outcomes()[0].note == "no route waits for approval");
}

TEST_CASE("An append to a closed route fails its step, and the mission goes on", "[operator_mission]")
{
  auto simulation = f150_simulation();
  auto runner = runner_for(R"({ "steps": [
    { "waypoints": [[0, 0], [40, 0], [40, 40]], "closed": true },
    { "waypoints": [[80, 0]], "mode": "append" },
    { "gear": "drive" } ] })");

  run_mission(runner, simulation, 1.0);

  CHECK_FALSE(runner.passed());
  REQUIRE(runner.outcomes().size() == 3);
  CHECK_FALSE(runner.outcomes()[1].met);
  CHECK(runner.outcomes()[2].met);
}

TEST_CASE("A mission emergency stop step stops and latches, Drive fails while latched, and release allows Drive",
  "[operator_mission][estop]")
{
  auto simulation = f150_simulation();
  auto runner = runner_for(R"({ "steps": [
    { "gear": "drive" },
    { "waypoints": [[0, 0], [100, 0]] },
    { "wait_s": 6 },
    { "emergency_stop": true },
    { "wait": "parked" },
    { "gear": "drive" },
    { "emergency_stop": false },
    { "gear": "drive" } ] })");

  run_mission(runner, simulation, 30.0);

  REQUIRE(runner.outcomes().size() == 8);
  CHECK(runner.outcomes()[4].met);
  CHECK_FALSE(runner.outcomes()[5].met);
  CHECK(runner.outcomes()[6].met);
  CHECK(runner.outcomes()[7].met);
  CHECK(simulation.guidance().status().gear == control::Gear::drive);
}

TEST_CASE("A mission emergency stop step takes true or false", "[operator_mission][estop]")
{
  const auto steps = steps_of(R"({ "steps": [ { "emergency_stop": true }, { "emergency_stop": false } ] })");

  CHECK(std::get<app::EmergencyStopStep>(steps[0]).engage);
  CHECK_FALSE(std::get<app::EmergencyStopStep>(steps[1]).engage);
  CHECK_FALSE(app::parse_operator_mission(json::parse(R"({ "steps": [ { "emergency_stop": "now" } ] })")).has_value());
}

TEST_CASE("A mission with the planner's map finds a route that ends on a cliff wall impassable", "[operator_mission]")
{
  auto settings = shipped::settings();
  settings.vehicle = "f150";
  settings.terrain = "cliffs";
  for (auto& terrain : settings.terrains) { terrain.confidence = 1.0; }
  for (auto& surface : settings.surfaces) { surface.confidence = 1.0; }
  auto simulation =
    std::get<app::AckermannSimulation>(app::make_simulation(settings, { .x = 45.0, .y = 0.0, .yaw = -M_PI / 2.0 }));
  simulation.set_gear(control::Gear::park);
  auto runner = runner_for(R"({ "steps": [
    { "auto_approve": false },
    { "waypoints": [[45, 0], [45, -25.5]] },
    { "wait": "pending" },
    { "expect_verdict": "impassable" } ] })");
  runner.set_world(settings);

  run_mission(runner, simulation, 1.0);

  CHECK(runner.passed());
  const auto& preview = runner.supervisor().last_preview();
  REQUIRE(preview.has_value());
  REQUIRE(preview->impasse.has_value());
  CHECK(preview->impasse->kind == control::ImpasseKind::lethal_ground);
}

TEST_CASE("A route step notes the legs that route search changed", "[operator_mission]")
{
  auto settings = shipped::settings();
  settings.vehicle = "f150";
  settings.terrain = "cliffs";
  for (auto& terrain : settings.terrains) { terrain.confidence = 1.0; }
  for (auto& surface : settings.surfaces) { surface.confidence = 1.0; }
  auto simulation =
    std::get<app::AckermannSimulation>(app::make_simulation(settings, { .x = 0.0, .y = 0.0, .yaw = 0.0 }));
  auto runner = runner_for(R"({ "steps": [ { "waypoints": [[0, 0], [30, -12], [36, -22], [65, -22]] } ] })");
  runner.set_world(settings);

  run_mission(runner, simulation, 1.0);

  REQUIRE(runner.outcomes().size() == 1);
  CHECK(runner.outcomes().front().note.find("route search changed a leg") != std::string::npos);
}

TEST_CASE("A mission GNSS fault step takes a jump, an outage or a kind of fix, with an optional duration",
  "[operator_mission][fault]")
{
  const auto steps = steps_of(R"({ "steps": [
    { "gnss_fault": { "jump": [1.0, -2.0], "duration_s": 2 } },
    { "gnss_fault": { "outage": true, "duration_s": 10 } },
    { "gnss_fault": { "fix": "rtk_float" } } ] })");

  const auto& jump = std::get<app::GnssFaultStep>(steps[0]);
  CHECK(jump.kind == sim::GnssFaultKind::jump);
  CHECK(jump.jump.x() == 1.0);
  CHECK(jump.jump.y() == -2.0);
  CHECK(jump.duration == 2.0);
  CHECK(std::get<app::GnssFaultStep>(steps[1]).kind == sim::GnssFaultKind::outage);
  const auto& fix = std::get<app::GnssFaultStep>(steps[2]);
  CHECK(fix.kind == sim::GnssFaultKind::fix);
  CHECK(fix.fix == control::GnssFix::rtk_float);
  CHECK_FALSE(fix.duration.has_value());
}

TEST_CASE("A mission GNSS fault step names one fault", "[operator_mission][fault]")
{
  const auto parse = [](const char* text) { return app::parse_operator_mission(json::parse(text)).has_value(); };

  CHECK_FALSE(parse(R"({ "steps": [ { "gnss_fault": {} } ] })"));
  CHECK_FALSE(parse(R"({ "steps": [ { "gnss_fault": { "outage": true, "fix": "rtk_float" } } ] })"));
  CHECK_FALSE(parse(R"({ "steps": [ { "gnss_fault": { "jump": [1.0] } } ] })"));
  CHECK_FALSE(parse(R"({ "steps": [ { "gnss_fault": { "fix": "dgps" } } ] })"));
  CHECK_FALSE(parse(R"({ "steps": [ { "gnss_fault": { "outage": true, "duration_s": -1 } } ] })"));
}

TEST_CASE("A mission GNSS fault step fails without a GNSS receiver", "[operator_mission][fault]")
{
  // The shipped settings use the perfect sensor set: the truth provider gives the estimate.
  auto simulation = f150_simulation();
  auto runner = runner_for(R"({ "steps": [ { "gnss_fault": { "outage": true, "duration_s": 1 } } ] })");

  run_mission(runner, simulation, 1.0);

  REQUIRE(runner.outcomes().size() == 1);
  CHECK_FALSE(runner.outcomes()[0].met);
}

TEST_CASE("In a mission GNSS outage, the IMU carries the estimate, which states that it is less certain", "[operator_mission][fault]")
{
  auto settings = shipped::settings();
  settings.vehicle = "f150";
  settings.sensor_set = "rtk";
  auto simulation = std::get<app::AckermannSimulation>(app::make_simulation(settings, { .x = 0.0, .y = 0.0, .yaw = 0.0 }));
  auto runner = runner_for(R"({ "steps": [
    { "gear": "drive" },
    { "waypoints": [[0, 0], [100, 0]] },
    { "wait_s": 5 },
    { "gnss_fault": { "outage": true, "duration_s": 4 } },
    { "wait_s": 3 } ] })");
  double deviation_before = 0.0;
  while (not runner.finished() and simulation.time() < 8.0) {
    runner.advance(simulation);
    if (simulation.time() < 5.0) {
      deviation_before = simulation.last_estimate() ? simulation.last_estimate()->position_standard_deviation() : 0.0;
    }
    if (not runner.finished()) { simulation.step(); }
  }
  runner.stop(simulation.time());

  REQUIRE(runner.outcomes().size() == 5);
  CHECK(runner.outcomes()[3].met);
  REQUIRE(simulation.last_estimate().has_value());
  const auto& estimate = *simulation.last_estimate();
  const auto& truth = simulation.plant().state();
  CHECK(simulation.time() - estimate.valid_at < 0.1);
  CHECK(estimate.position_standard_deviation() > 2.0 * deviation_before);
  CHECK(std::hypot(estimate.state.x - truth.x, estimate.state.y - truth.y)
        < 3.0 * estimate.position_standard_deviation() + 0.06 * truth.speed);
}

TEST_CASE("A mission step switches sensors off and on", "[operator_mission]")
{
  const auto steps = app::parse_operator_mission(
    json::parse(R"({ "steps": [ { "sensors": { "gnss": true, "navigation_filter": false } } ] })"));

  REQUIRE(steps.has_value());
  CHECK(app::describe_step(steps->front()) == "switch gnss on, navigation_filter off");
}

TEST_CASE("A mission step refuses an unknown sensor and a value that is no switch", "[operator_mission]")
{
  CHECK_FALSE(app::parse_operator_mission(json::parse(R"({ "steps": [ { "sensors": { "sonar": false } } ] })")).has_value());
  CHECK_FALSE(app::parse_operator_mission(json::parse(R"({ "steps": [ { "sensors": { "gnss": 0 } } ] })")).has_value());
  CHECK_FALSE(app::parse_operator_mission(json::parse(R"({ "steps": [ { "sensors": {} } ] })")).has_value());
}
