#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <memory>
#include <string>
#include <variant>

#include "app/app_settings.hpp"
#include "app/telemetry.hpp"
#include "shipped_vehicles.hpp"

using Catch::Approx;

namespace {
// Rolling ground, sampled each 5 m from (-half, -half) to (half, half).
auto rolling_ground(double half) -> std::shared_ptr<const app::HeightGrid>
{
  const int points = static_cast<int>(2.0 * half / 5.0) + 1;
  app::HeightGrid grid{
    .origin_x = -half, .origin_y = -half, .spacing = 5.0, .columns = points, .rows = points, .heights = {}
  };
  for (int row = 0; row < points; ++row) {
    for (int column = 0; column < points; ++column) {
      grid.heights.push_back(2500.0 + 0.5 * std::sin(0.05 * (column * 5.0 - half)) * std::cos(0.05 * (row * 5.0 - half)));
    }
  }
  return std::make_shared<const app::HeightGrid>(std::move(grid));
}

auto settings_on(double half) -> app::AppSettings
{
  auto settings = shipped::settings();
  settings.vehicle = "f150";
  settings.elevation_samples = rolling_ground(half);
  return settings;
}

// The state of a vehicle that drives east for 5 s and then turns north for 2 s, with more elevation at 6 s when
// `extends`. It starts off the lines of the grid, where the slope changes at once.
auto drive_and_turn(const std::string& surface, bool extends) -> control::VehicleState
{
  auto settings = settings_on(100.0);
  settings.surface = surface;
  auto simulation = std::get<app::AckermannSimulation>(app::make_simulation(settings, { .x = 1.0, .y = 2.0 }));
  simulation.command_heading_speed({ .heading = 0.0, .speed = 5.0 });
  bool extended = false;
  bool turned = false;
  while (simulation.time() < 7.0) {
    if (not turned and simulation.time() >= 5.0) {
      simulation.command_heading_speed({ .heading = 1.5, .speed = 5.0 });
      turned = true;
    }
    if (extends and not extended and simulation.time() >= 6.0) {
      settings.elevation_samples = rolling_ground(300.0);
      app::apply_elevation(simulation, settings);
      extended = true;
    }
    simulation.step();
  }
  return simulation.plant().state();
}
}// namespace

TEST_CASE("A vehicle drives on as before when it gets the elevation of more ground", "[elevation_extension]")
{
  const auto extended = drive_and_turn("dry", true);
  const auto as_before = drive_and_turn("dry", false);

  CHECK(extended.x == Approx(as_before.x).margin(1e-6));
  CHECK(extended.y == Approx(as_before.y).margin(1e-6));
  CHECK(extended.speed == Approx(as_before.speed).margin(1e-6));
}

TEST_CASE("A slide goes on when the vehicle gets the elevation of more ground", "[elevation_extension]")
{
  const auto extended = drive_and_turn("ice", true);
  const auto as_before = drive_and_turn("ice", false);

  CHECK(extended.x == Approx(as_before.x).margin(1e-6));
  CHECK(extended.y == Approx(as_before.y).margin(1e-6));
  CHECK(extended.yaw == Approx(as_before.yaw).margin(1e-6));
  CHECK(as_before.x > 10.0);// it drives, and does not spin its wheels in place
}

TEST_CASE("A vehicle drives on the real slopes past the first elevation when it gets more", "[elevation_extension]")
{
  auto settings = settings_on(100.0);
  auto simulation = std::get<app::AckermannSimulation>(app::make_simulation(settings, {}));
  REQUIRE(simulation.plant().terrain().gradient(200.0, 10.0).east == 0.0);

  settings.elevation_samples = rolling_ground(300.0);
  app::apply_elevation(simulation, settings);

  CHECK(std::abs(simulation.plant().terrain().gradient(200.0, 10.0).east) > 0.005);
}

TEST_CASE("The terrain message covers the area with real elevation and names it", "[elevation_extension]")
{
  const auto message = app::terrain_to_json(app::active_terrain(settings_on(300.0)), "flat", 1);

  CHECK(message.at("bounds") == nlohmann::json{ -300.0, -300.0, 300.0, 300.0 });
  CHECK(message.at("elevation_window") == message.at("bounds"));
}

TEST_CASE("The terrain message of a large area has a limited number of heights", "[elevation_extension]")
{
  const auto message = app::terrain_to_json(app::active_terrain(settings_on(2000.0)), "flat", 1);

  CHECK(message.at("heights").size() < 110'000);
  CHECK(message.at("spacing").get<double>() > 5.0);
}

TEST_CASE("The terrain message without real elevation has no elevation window", "[elevation_extension]")
{
  CHECK(app::terrain_to_json(app::active_terrain(shipped::settings()), "flat", 1).at("elevation_window").is_null());
}

TEST_CASE("The costmap message of a large map has a limited number of values", "[elevation_extension]")
{
  const costmap::Costmap map{ costmap::GridGeometry::covering({ 0, 0 }, { 1000, 800 }, 0.5), {} };

  const auto message = app::costmap_to_json(map, 1);

  CHECK(message.at("values").size() <= 1'000'000);
  CHECK(message.at("values").size() == message.at("columns").get<std::size_t>() * message.at("rows").get<std::size_t>());
  CHECK(message.at("columns").get<double>() * message.at("resolution").get<double>() >= 1000.0);
}
