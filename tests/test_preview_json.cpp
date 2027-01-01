#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <vector>

#include "planning/route_gate.hpp"
#include "costmap/costmap.hpp"
#include "app/telemetry.hpp"
#include "shipped_vehicles.hpp"

using Catch::Approx;

namespace {
const control::MapFrame map_frame{ { .latitude_deg = 30.0, .longitude_deg = -97.0, .altitude = 0.0 } };
const control::SpeedProfileParams profile{
  .cruise_speed = 5.0, .max_lateral_acceleration = 2.0, .max_acceleration = 1.5, .max_deceleration = 2.0
};

auto preview(const std::optional<planning::MapVerdict>& map) -> planning::RoutePreview
{
  const planning::RouteRequest route{ .waypoints = { { 0, 0 }, { 100, 0 } } };
  return planning::preview_route(route, control::Course{ route.waypoints, route.closure, profile }, {}, map);
}

const planning::MapVerdict lethal_at_40{ .cost = { .length = 100.0, .highest = 254.0, .mean = 30.0, .first_lethal = 40.0 },
  .impasse = control::Impasse{ .distance = 40.0, .grade = 0.0, .kind = control::ImpasseKind::lethal_ground } };
}// namespace

TEST_CASE("The preview message names an impasse on lethal ground", "[preview_json]")
{
  const auto message = app::preview_to_json(preview(lethal_at_40), map_frame);

  CHECK(message["verdict"]["impasse"]["kind"] == "lethal_ground");
  CHECK(message["verdict"]["impasse"]["x"].get<double>() == Approx(40.0));
}

TEST_CASE("The preview message gives the route cost from the planner's map", "[preview_json]")
{
  const auto message = app::preview_to_json(preview(lethal_at_40), map_frame);

  CHECK(message["cost"]["mean"].get<double>() == Approx(30.0));
  CHECK(message["cost"]["highest"].get<double>() == Approx(254.0));
}

TEST_CASE("The preview message without a planner's map has a null route cost", "[preview_json]")
{
  const auto message = app::preview_to_json(preview(std::nullopt), map_frame);

  CHECK(message["cost"].is_null());
}

TEST_CASE("The frame gives the drive that the actuators apply: the full brakes of a parked vehicle", "[preview_json]")
{
  auto settings = shipped::settings();
  settings.vehicle = "f150";
  app::AnySimulation simulation = app::make_simulation(settings, { .x = 0.0, .y = 0.0, .yaw = 0.0 });
  auto& active = std::get<app::AckermannSimulation>(simulation);
  active.set_gear(control::Gear::park);
  for (int i = 0; i < 2000; ++i) { active.step(); }

  const auto frame = app::frame_to_json(simulation, map_frame, false, 0);

  CHECK(frame["vehicle"]["applied_drive"].get<double>() < -6.0);
}

namespace {
// An F-150 in Drive on a lane beside the foot of the cliffs, on terrain and surface maps of confidence 1. Its outline
// first covers the wall 41.6 m along the route, near the turn onto the lane.
auto f150_beside_the_cliff() -> app::AnySimulation
{
  auto settings = shipped::settings();
  settings.vehicle = "f150";
  settings.terrain = "cliffs";
  for (auto& preset : settings.terrains) { preset.confidence = 1.0; }
  for (auto& preset : settings.surfaces) { preset.confidence = 1.0; }
  app::AnySimulation simulation = app::make_simulation(settings, { .x = 0.0, .y = 0.0, .yaw = 0.0 });
  auto& active = std::get<app::AckermannSimulation>(simulation);
  active.follow_waypoints({ { 0, 0 }, { 30, -12 }, { 36, -22 }, { 65, -22 } }, control::PathClosure::open);
  active.set_gear(control::Gear::drive);
  return simulation;
}
}// namespace

TEST_CASE("The frame gives the result of the check beside the status of the solver", "[preview_json][qp_check]")
{
  auto settings = shipped::settings();
  settings.vehicle = "f150";
  app::AnySimulation simulation = app::make_simulation(settings, { .x = 0.0, .y = 0.0, .yaw = 0.0 });
  auto& active = std::get<app::AckermannSimulation>(simulation);
  active.follow_waypoints({ { 0, 0 }, { 50, 0 } }, control::PathClosure::open);
  active.set_gear(control::Gear::drive);
  const auto drive_on = [&](int steps) {
    for (int i = 0; i < steps; ++i) { active.step(); }
  };
  drive_on(100);
  const auto accepted = app::frame_to_json(simulation, map_frame, false, 0)["solver"];
  auto config = active.controller().config();
  config.qp_check = { .enabled = true, .move = 0.0, .distance = 0.0 };
  active.controller().set_config(config);
  drive_on(10);// less than the solver failure time, so the emergency stop does not hold the vehicle yet

  const auto rejected = app::frame_to_json(simulation, map_frame, false, 0)["solver"];

  CHECK(accepted["ok"] == true);
  CHECK(accepted["check"] == "accepted");
  CHECK(rejected["ok"] == false);
  CHECK(rejected["status"] == "solved");
  CHECK(rejected["check"] == "out_of_tolerance");
}

TEST_CASE("The frame names the lethal ground that blocks the course and the hold short of it", "[preview_json]")
{
  auto simulation = f150_beside_the_cliff();
  auto& active = std::get<app::AckermannSimulation>(simulation);
  for (int i = 0; i < 4000 and not active.guidance().status().held_short; ++i) { active.step(); }

  const auto frame = app::frame_to_json(simulation, map_frame, false, 0);

  CHECK(frame["guidance"]["held_short"] == true);
  CHECK(frame["guidance"]["blocked"]["distance"].get<double>() == Approx(41.6).margin(0.5));
  CHECK(frame["guidance"]["blocked"]["x"].get<double>() == Approx(34.8).margin(1.0));
  CHECK(frame["guidance"]["blocked"]["y"].get<double>() == Approx(-20.0).margin(1.0));
}

TEST_CASE("The frame has a null blockage on an open course", "[preview_json]")
{
  auto settings = shipped::settings();
  settings.vehicle = "f150";
  app::AnySimulation simulation = app::make_simulation(settings, { .x = 0.0, .y = 0.0, .yaw = 0.0 });

  const auto frame = app::frame_to_json(simulation, map_frame, false, 0);

  CHECK(frame["guidance"]["blocked"].is_null());
  CHECK(frame["guidance"]["held_short"] == false);
}

TEST_CASE("The frame gives the corridor of the route, and no path beside it while the vehicle is on the route", "[preview_json]")
{
  auto settings = shipped::settings();
  settings.vehicle = "f150";
  std::get<app::AckermannSetup>(settings.vehicles.at("f150").setup).guidance.shift.enabled = true;
  app::AnySimulation simulation = app::make_simulation(settings, { .x = 0.0, .y = 0.0, .yaw = 0.0 });
  auto& active = std::get<app::AckermannSimulation>(simulation);
  active.follow_waypoints({ { 0, 0 }, { 60, 0 } }, control::PathClosure::open);

  const auto frame = app::frame_to_json(simulation, map_frame, false, 0);

  CHECK(frame["guidance"]["shift"]["corridor"].get<double>() == Approx(5.1));
  CHECK(frame["guidance"]["shift"]["offset"].get<double>() == Approx(0.0));
  CHECK(frame["guidance"]["shift"]["path"].is_null());
}

TEST_CASE("The preview message gives the corridor that the operator approves", "[preview_json]")
{
  const auto message = app::preview_to_json(preview(std::nullopt), map_frame, 2.5);
  CHECK(message["corridor"].get<double>() == Approx(2.5));
}

TEST_CASE("The preview message gives the operator's waypoints and the legs that search changed", "[preview_json]")
{
  auto shaped = preview(std::nullopt);
  shaped.shaped_legs = { { .leg = 0, .from = { 0, 0 }, .to = { 100, 0 }, .added_length = 12.5 } };

  const auto message = app::preview_to_json(shaped, map_frame);

  CHECK(message["drawn"].size() == 2);
  CHECK(message["drawn"][1][0].get<double>() == Approx(100.0));
  REQUIRE(message["shaped"].size() == 1);
  CHECK(message["shaped"][0]["added_length"].get<double>() == Approx(12.5));
  CHECK(message["shaped"][0]["to"][0].get<double>() == Approx(100.0));
}

TEST_CASE("The costmap message gives the grid and the nav2 value of each cell, row by row", "[preview_json]")
{
  costmap::Costmap map{ { .origin_x = -1.0, .origin_y = 2.0, .resolution = 0.5, .columns = 3, .rows = 2 }, {} };
  map.set_layer("ground", [](costmap::Point center) {
    return costmap::Estimate{ .value = center.x < 0.0 ? 10.0 : 254.0, .confidence = 1.0 };
  });
  map.rebuild();

  const auto message = app::costmap_to_json(map, 7);

  CHECK(message["version"] == 7);
  CHECK(message["origin_x"].get<double>() == Approx(-1.0));
  CHECK(message["origin_y"].get<double>() == Approx(2.0));
  CHECK(message["resolution"].get<double>() == Approx(0.5));
  CHECK(message["columns"] == 3);
  CHECK(message["rows"] == 2);
  const auto expected = map.nav2_values();
  CHECK(message["values"].get<std::vector<int>>() == std::vector<int>(expected.begin(), expected.end()));
}

namespace {
auto small_map(double origin_x) -> costmap::Costmap
{
  costmap::Costmap map{ { .origin_x = origin_x, .origin_y = 0.0, .resolution = 0.5, .columns = 3, .rows = 2 }, {} };
  map.set_layer("ground", [](costmap::Point) { return costmap::Estimate{ .value = 10.0, .confidence = 1.0 }; });
  map.rebuild();
  return map;
}
}// namespace

TEST_CASE("The version of a moving map stays while the map stays the same", "[preview_json][local_map]")
{
  app::MapWindowVersion tracker;
  const auto map = small_map(0.0);
  const int first = tracker.observe(&map);
  CHECK(tracker.observe(&map) == first);
}

TEST_CASE("The version of a moving map changes when the map moves", "[preview_json][local_map]")
{
  app::MapWindowVersion tracker;
  auto map = small_map(0.0);
  const int first = tracker.observe(&map);
  map.recenter({ .x = 5.0, .y = 0.5 });
  CHECK(tracker.observe(&map) != first);
}

TEST_CASE("The version of a moving map changes when its cells change", "[preview_json][local_map]")
{
  app::MapWindowVersion tracker;
  auto map = small_map(0.0);
  const int first = tracker.observe(&map);
  map.set_layer("ground", [](costmap::Point) { return costmap::Estimate{ .value = 254.0, .confidence = 1.0 }; });
  map.rebuild();
  CHECK(tracker.observe(&map) != first);
}

TEST_CASE("The version of a moving map changes when the map goes away", "[preview_json][local_map]")
{
  app::MapWindowVersion tracker;
  const auto map = small_map(0.0);
  const int first = tracker.observe(&map);
  CHECK(tracker.observe(nullptr) != first);
}

TEST_CASE("The version of a moving map changes when its frame moves", "[preview_json][local_map][odom]")
{
  app::MapWindowVersion tracker;
  const auto map = small_map(0.0);
  const int first = tracker.observe(&map);
  CHECK(tracker.observe(&map, { .translation = { 1.0, 0.0 } }) != first);
}

TEST_CASE("The costmap message gives where the frame of the grid lies in map", "[preview_json][local_map][odom]")
{
  const auto message = app::costmap_to_json(small_map(0.0), 1, { .translation = { 1.0, 2.0 }, .rotation = 0.5 });
  CHECK(message["frame"].get<std::vector<double>>() == std::vector<double>{ 1.0, 2.0, 0.5 });
}
