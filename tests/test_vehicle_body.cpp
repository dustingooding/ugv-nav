#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>

#include "control/vehicle_body.hpp"

using Catch::Approx;

namespace {
constexpr double g = control::standard_gravity;

auto frictionless() -> control::VehicleBody
{
  return { .mass = 1000.0, .rolling_resistance = 0.0, .drag_area = 0.0, .traction_coefficient = 0.9, .max_drive_power = 1e9 };
}
}// namespace

TEST_CASE("Vehicle body: road load on a slope is gravity along the slope", "[vehicle_body]")
{
  const double slope = 0.2;
  const double pitch = std::atan(slope);

  CHECK(control::road_load(frictionless(), 5.0, slope) == Approx(g * std::sin(pitch)));
  CHECK(control::road_load(frictionless(), 5.0, -slope) == Approx(-g * std::sin(pitch)));
}

TEST_CASE("Vehicle body: rolling resistance and drag oppose forward motion and vanish at rest", "[vehicle_body]")
{
  auto body = frictionless();
  body.rolling_resistance = 0.02;
  body.drag_area = 0.7;

  const double at_speed = control::road_load(body, 10.0, 0.0);
  const double expected = 0.02 * g + 0.5 * control::air_density * 0.7 * 100.0 / body.mass;
  CHECK(at_speed == Approx(expected).epsilon(1e-3));
  CHECK(control::road_load(body, 0.0, 0.0) == Approx(0.0));
}

TEST_CASE("Vehicle body: drive is limited by traction on the slope and by power at speed", "[vehicle_body]")
{
  auto body = frictionless();
  body.max_drive_power = 30'000.0;

  const auto steep = control::drive_limits(body, 1.0, 0.5);
  CHECK(steep.max_drive == Approx(0.9 * g * std::cos(std::atan(0.5))));
  CHECK(steep.max_brake == Approx(steep.max_drive));

  const auto fast = control::drive_limits(body, 20.0, 0.0);
  CHECK(fast.max_drive == Approx(30'000.0 / (1000.0 * 20.0)));
}
