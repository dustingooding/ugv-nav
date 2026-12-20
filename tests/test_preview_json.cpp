#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <vector>

#include "app/route_gate.hpp"
#include "app/telemetry.hpp"
#include "shipped_vehicles.hpp"

using Catch::Approx;

namespace {
const control::MapFrame map_frame{ { .latitude_deg = 30.0, .longitude_deg = -97.0, .altitude = 0.0 } };
const control::SpeedProfileParams profile{
  .cruise_speed = 5.0, .max_lateral_acceleration = 2.0, .max_acceleration = 1.5, .max_deceleration = 2.0
};

auto preview(const std::optional<app::MapVerdict>& map) -> app::RoutePreview
{
  const app::RouteRequest route{ .waypoints = { { 0, 0 }, { 100, 0 } } };
  return app::preview_route(route, control::Course{ route.waypoints, route.closure, profile }, {}, map);
}

const app::MapVerdict lethal_at_40{ .cost = { .length = 100.0, .highest = 254.0, .mean = 30.0, .first_lethal = 40.0 },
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
