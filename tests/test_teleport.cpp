#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <memory>
#include <string>
#include <variant>

#include <nlohmann/json.hpp>

#include "app/app_settings.hpp"
#include "app/teleport.hpp"
#include "app/zone_input.hpp"
#include "shipped_vehicles.hpp"

using Catch::Approx;
using nlohmann::json;

namespace {
constexpr double new_height{ 2500.0 };// [m]
const control::GeodeticPosition moab{ .latitude_deg = 38.5733, .longitude_deg = -109.5498 };

auto level_ground(double height) -> std::shared_ptr<const app::HeightGrid>
{
  return std::make_shared<const app::HeightGrid>(app::HeightGrid{
    .origin_x = -50.0,
    .origin_y = -50.0,
    .spacing = 100.0,
    .columns = 2,
    .rows = 2,
    .heights = { height, height, height, height } });
}

// A vehicle that drives at 5 m/s, 30 m or more from the origin, with a zone and an elevation grid.
struct Session
{
  app::AppSettings settings;
  app::AnySimulation simulation;
};

auto driving_session(const std::string& vehicle) -> Session
{
  auto settings = shipped::settings();
  settings.vehicle = vehicle;
  settings.elevation_samples = level_ground(100.0);
  app::declare_zones(settings,
    { { .name = "pond", .kind = costmap::ZoneKind::keep_out, .boundary = { { 0, 50 }, { 10, 50 }, { 10, 60 } } } });
  auto simulation = app::make_simulation(settings, {});
  std::visit(
    [](auto& active) {
      active.command_heading_speed({ .heading = 0.0, .speed = 5.0 });
      while (active.time() < 10.0) { active.step(); }
    },
    simulation);
  return { std::move(settings), std::move(simulation) };
}

void step_for(app::AnySimulation& simulation, double duration)
{
  std::visit(
    [&](auto& active) {
      const double end = active.time() + duration;
      while (active.time() < end) { active.step(); }
    },
    simulation);
}

auto true_state(const app::AnySimulation& simulation) -> control::VehicleState
{
  return std::visit([](const auto& active) { return app::vehicle_of(active).state(); }, simulation);
}

auto guidance_status(const app::AnySimulation& simulation)
{
  return std::visit([](const auto& active) { return active.guidance().status(); }, simulation);
}

auto teleport_body() -> json
{
  return { { "position", { 38.5733, -109.5498 } },
    { "elevation",
      { { "origin_x", 0.0 },
        { "origin_y", 0.0 },
        { "spacing", 5.0 },
        { "columns", 2 },
        { "rows", 2 },
        { "heights", { 1.0, 2.0, 3.0, 4.0 } } } } };
}
}// namespace

TEST_CASE("A teleport puts a moving vehicle at rest at the origin", "[teleport]")
{
  auto [settings, simulation] = driving_session("f150");
  REQUIRE(true_state(simulation).x > 30.0);

  app::teleport(simulation, settings, { .position = moab, .elevation = level_ground(new_height) });

  CHECK(true_state(simulation).x == Approx(0.0).margin(1e-9));
  CHECK(true_state(simulation).y == Approx(0.0).margin(1e-9));
  CHECK(true_state(simulation).speed == 0.0);
}

TEST_CASE("After a teleport the vehicle stays in Park with no command", "[teleport]")
{
  auto [settings, simulation] = driving_session("f150");

  app::teleport(simulation, settings, { .position = moab, .elevation = level_ground(new_height) });
  step_for(simulation, 3.0);

  CHECK(guidance_status(simulation).gear == control::Gear::park);
  CHECK(true_state(simulation).x == Approx(0.0).margin(0.05));
}

TEST_CASE("After a teleport the vehicle drives a new command on the ground of the new place", "[teleport]")
{
  for (const std::string vehicle : { "f150", "x_maxx", "warthog" }) {
    CAPTURE(vehicle);
    auto [settings, simulation] = driving_session(vehicle);

    app::teleport(simulation, settings, { .position = moab, .elevation = level_ground(new_height) });
    std::visit(
      [](auto& active) {
        active.command_heading_speed({ .heading = 0.0, .speed = 3.0 });
        active.set_gear(control::Gear::drive);
      },
      simulation);
    step_for(simulation, 8.0);

    CHECK(true_state(simulation).x > 5.0);
    CHECK(app::active_terrain(settings).height(0.0, 0.0) == Approx(new_height));
  }
}

TEST_CASE("A teleport moves the datum of the session", "[teleport]")
{
  auto [settings, simulation] = driving_session("f150");

  app::teleport(simulation, settings, { .position = moab, .elevation = nullptr });

  CHECK(settings.datum.latitude_deg == moab.latitude_deg);
  CHECK(settings.datum.longitude_deg == moab.longitude_deg);
}

TEST_CASE("A teleport without elevation removes the elevation of the old place", "[teleport]")
{
  auto [settings, simulation] = driving_session("f150");

  app::teleport(simulation, settings, { .position = moab, .elevation = nullptr });

  CHECK(settings.elevation_samples == nullptr);
}

TEST_CASE("A teleport removes the zones of the old place", "[teleport]")
{
  auto [settings, simulation] = driving_session("f150");

  app::teleport(simulation, settings, { .position = moab, .elevation = nullptr });

  CHECK(app::active_zones(settings).empty());
}

TEST_CASE("A teleport keeps an emergency stop engaged", "[teleport]")
{
  auto [settings, simulation] = driving_session("f150");
  std::visit([](auto& active) { active.emergency_stop(); }, simulation);

  app::teleport(simulation, settings, { .position = moab, .elevation = nullptr });

  CHECK(guidance_status(simulation).emergency_stopped);
}

TEST_CASE("A teleport request has the place and its elevation", "[teleport]")
{
  const auto request = app::parse_teleport_request(teleport_body());

  REQUIRE(request);
  CHECK(request->position.latitude_deg == 38.5733);
  CHECK(request->position.longitude_deg == -109.5498);
  REQUIRE(request->elevation);
  CHECK(request->elevation->height(5.0, 5.0) == Approx(4.0));
}

TEST_CASE("A teleport request can leave out the elevation", "[teleport]")
{
  auto body = teleport_body();
  body.erase("elevation");

  const auto request = app::parse_teleport_request(body);

  REQUIRE(request);
  CHECK(request->elevation == nullptr);
  CHECK(request->position.latitude_deg == 38.5733);
}

TEST_CASE("A teleport request with a latitude out of range is refused", "[teleport]")
{
  auto body = teleport_body();
  body["position"] = { -109.5498, 38.5733 };

  CHECK_FALSE(app::parse_teleport_request(body));
}

TEST_CASE("A teleport request with an invalid elevation grid is refused", "[teleport]")
{
  auto body = teleport_body();
  body["elevation"]["spacing"] = 0.0;

  CHECK_FALSE(app::parse_teleport_request(body));
}
