#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <algorithm>
#include <cmath>
#include <string>
#include <variant>
#include <vector>

#include "app/app_settings.hpp"
#include "shipped_vehicles.hpp"
#include "sim/closed_loop_simulation.hpp"

using sim::VehicleSensor;

// What each vehicle does on a slope when its IMU falls silent or its fixes end, and how true the stated deviation of
// its position stays without fixes.
namespace {

const std::vector<control::Waypoint> uphill{ { 0.0, 0.0 }, { 400.0, 0.0 } };
const std::vector<control::Waypoint> downhill{ { 0.0, 0.0 }, { -400.0, 0.0 } };
const std::vector<control::Waypoint> across{ { 0.0, 0.0 }, { -180.0, 360.0 } };// level on the incline

// A vehicle on the incline (6% to the east, 3% to the north), at the start of a straight course and along it.
auto vehicle_on_incline(const std::string& vehicle, const std::vector<control::Waypoint>& course) -> app::AnySimulation
{
  auto settings = shipped::settings();
  settings.vehicle = vehicle;
  settings.sensor_set = "rtk";
  settings.terrain = "incline";
  const auto& end = course.back();
  auto simulation = app::make_simulation(settings, { .yaw = std::atan2(end.y, end.x) });
  std::visit([&](auto& active) { active.follow_waypoints(course, control::PathClosure::open); }, simulation);
  return simulation;
}

void drive_until(auto& simulation, double time)
{
  while (simulation.time() < time) { simulation.step(); }
}

auto position_error(const auto& simulation) -> double
{
  const auto& estimate = simulation.last_estimate()->state;
  const auto truth = simulation.plant().state();
  return std::hypot(estimate.x - truth.x, estimate.y - truth.y);
}
}// namespace

TEST_CASE("With its IMU silent on a slope, each vehicle brakes to a stop and holds", "[sensor_loss]")
{
  const auto vehicle = GENERATE(as<std::string>{}, "f150", "warthog", "x_maxx");
  const auto& course = GENERATE_REF(uphill, downhill, across);
  const double silent_at = GENERATE(2.2, 2.6, 3.0, 4.0, 10.0);
  CAPTURE(vehicle, course.back().x, silent_at);
  auto simulation = vehicle_on_incline(vehicle, course);
  std::visit(
    [&](auto& active) {
      drive_until(active, silent_at);
      active.set_silent_sensors({ VehicleSensor::imu });
      // The runtime sees the loss after 0.3 s, and the change from the drive to the brakes takes about 0.2 s.
      drive_until(active, silent_at + 1.0);
      const double speed_on_brakes = active.plant().state().speed;

      double fastest = 0.0;
      while (active.time() < silent_at + 15.0) {
        active.step();
        fastest = std::max(fastest, active.plant().state().speed);
      }

      CHECK(active.guidance().status().emergency_stop_cause == control::EmergencyStopCause::state_lost);
      CHECK(std::holds_alternative<control::Holding>(active.guidance().status().motion));
      CHECK(fastest < speed_on_brakes + 0.1);
      CHECK(std::abs(active.plant().state().speed) < 0.05);
    },
    simulation);
}

TEST_CASE("On the speed of the state estimator, the direct gate stops a hung vehicle on a slope, and Drive releases it",
  "[sensor_loss][direct_gate]")
{
  const auto vehicle = GENERATE(as<std::string>{}, "f150", "x_maxx");
  const auto& course = GENERATE_REF(uphill, downhill, across);
  CAPTURE(vehicle, course.back().x);
  auto simulation = vehicle_on_incline(vehicle, course);
  auto& active = std::get<app::AckermannSimulation>(simulation);
  drive_until(active, 12.0);
  REQUIRE(active.plant().state().speed > 2.0);
  REQUIRE_FALSE(active.command_gate()->is_stopping());

  active.silence_controller(true);
  drive_until(active, 25.0);
  CHECK(active.command_gate()->is_stopping());
  CHECK(std::abs(active.plant().state().speed) < 0.01);

  active.silence_controller(false);
  drive_until(active, 26.0);
  active.set_gear(control::Gear::drive);
  drive_until(active, 30.0);
  CHECK_FALSE(active.command_gate()->is_stopping());
  CHECK(active.plant().state().speed > 1.0);
}

TEST_CASE("Without fixes, each vehicle that holds on a slope keeps its position", "[sensor_loss]")
{
  const auto vehicle = GENERATE(as<std::string>{}, "f150", "warthog", "x_maxx");
  const auto& course = GENERATE_REF(uphill, downhill, across);
  CAPTURE(vehicle, course.back().x);
  auto simulation = vehicle_on_incline(vehicle, course);
  std::visit(
    [&](auto& active) {
      REQUIRE(active.add_gnss_fault({ .kind = sim::GnssFaultKind::outage, .start = 8.0, .end = 200.0 }));
      drive_until(active, 12.0);
      active.set_gear(control::Gear::park);
      drive_until(active, 30.0);
      const double at_first = active.last_estimate()->position_standard_deviation();
      const double error_at_first = position_error(active);

      drive_until(active, 90.0);

      CHECK(active.last_estimate()->position_standard_deviation() < at_first + 0.05);
      CHECK(position_error(active) < error_at_first + 0.05);
    },
    simulation);
}
