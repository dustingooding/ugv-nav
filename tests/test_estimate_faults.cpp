#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <string>
#include <variant>
#include <vector>

#include "app/app_settings.hpp"
#include "shipped_vehicles.hpp"
#include "sim/closed_loop_simulation.hpp"

using Catch::Approx;
using sim::VehicleSensor;

// What an F-150 on RTK does at 8 m/s on a straight course when its fixes jump, or its sensors fall silent.
namespace {
constexpr double fault_at{ 12.0 };// [s] the vehicle drives at its cruise speed

const costmap::Zone pond{ "pond",
  costmap::ZoneKind::keep_out,
  { { 60.0, 1.8 }, { 200.0, 1.8 }, { 200.0, 9.0 }, { 60.0, 9.0 } } };

auto f150_at_the_start(bool beside_pond = false) -> app::AckermannSimulation
{
  auto settings = shipped::settings();
  settings.vehicle = "f150";
  settings.sensor_set = "rtk";
  auto simulation = std::get<app::AckermannSimulation>(app::make_simulation(settings, {}));
  if (beside_pond) {
    const auto chassis = app::setup_for<app::AckermannSimulation>(settings).plant.chassis;
    simulation.set_zones({ pond }, control::footprint_of(chassis));
  }
  simulation.follow_waypoints({ { 0.0, 0.0 }, { 400.0, 0.0 } }, control::PathClosure::open);
  return simulation;
}

auto f150_on_a_straight(bool beside_pond = false) -> app::AckermannSimulation
{
  auto simulation = f150_at_the_start(beside_pond);
  while (simulation.time() < fault_at) { simulation.step(); }
  return simulation;
}

// [m/s²] The highest road load that the vehicle believes in while it drives on.
auto highest_load(app::AckermannSimulation& simulation, double duration) -> double
{
  double highest = 0.0;
  const double end = simulation.time() + duration;
  while (simulation.time() < end) {
    simulation.step();
    highest = std::max(highest, std::abs(simulation.ground().resistance));
  }
  return highest;
}

struct Drive
{
  double most_lateral_acceleration{};// [m/s²] of the vehicle
  double most_offset{};// [m] of the vehicle from the course
  double last_offset{};// [m]
  bool urgent{ false };
  bool breached{ false };
};

auto drive_on(app::AckermannSimulation& simulation, double duration) -> Drive
{
  Drive drive;
  const double end = simulation.time() + duration;
  double yaw = simulation.plant().state().yaw;
  while (simulation.time() < end) {
    simulation.step();
    const auto& state = simulation.plant().state();
    const double yaw_rate = (state.yaw - yaw) / simulation.physics_dt();
    yaw = state.yaw;
    drive.most_lateral_acceleration = std::max(drive.most_lateral_acceleration, std::abs(yaw_rate * state.speed));
    drive.most_offset = std::max(drive.most_offset, std::abs(state.y));
    drive.last_offset = std::abs(state.y);
    const auto& status = simulation.guidance().status();
    drive.urgent = drive.urgent or status.urgent_stop;
    drive.breached = drive.breached or status.zone_breach.has_value();
  }
  return drive;
}

auto jump_of(double north, double duration, double start) -> sim::GnssFault
{
  return { .kind = sim::GnssFaultKind::jump, .jump = { 0.0, north }, .start = start, .end = start + duration };
}
}// namespace

TEST_CASE("Fixes that are 1 m wrong for 1 s do not steer the vehicle", "[estimate_faults]")
{
  auto undisturbed = f150_on_a_straight();
  const auto without = drive_on(undisturbed, 5.0);
  auto simulation = f150_on_a_straight();
  REQUIRE(simulation.add_gnss_fault(jump_of(1.0, 1.0, simulation.time())));

  const auto with = drive_on(simulation, 5.0);

  CHECK(with.most_lateral_acceleration < without.most_lateral_acceleration + 0.05);
  CHECK(with.most_offset < without.most_offset + 0.03);
  CHECK(simulation.last_estimate()->rejected_fixes >= 8);
  CHECK(simulation.last_estimate()->position_resets == 0);
}

TEST_CASE("After a correction of 1 m, the vehicle goes to its new place on the course in comfort", "[estimate_faults]")
{
  auto undisturbed = f150_on_a_straight();
  const auto without = drive_on(undisturbed, 11.0);
  auto simulation = f150_on_a_straight();
  REQUIRE(simulation.add_gnss_fault(jump_of(1.0, 60.0, simulation.time())));

  // The filter takes the new position after 3 s. The vehicle then moves over by 1 m in about 5 s.
  const auto with = drive_on(simulation, 11.0);

  CHECK(simulation.last_estimate()->position_resets == 1);
  CHECK(with.most_lateral_acceleration < without.most_lateral_acceleration + 0.6);
  CHECK(with.last_offset == Approx(1.0).margin(0.15));
}

TEST_CASE("Wrong fixes that put the vehicle into a zone for 1 s do not stop it", "[estimate_faults]")
{
  auto simulation = f150_on_a_straight(true);
  REQUIRE(simulation.add_gnss_fault(jump_of(1.5, 1.0, simulation.time())));

  const auto drive = drive_on(simulation, 4.0);

  CHECK_FALSE(drive.urgent);
  CHECK_FALSE(drive.breached);
}

TEST_CASE("A correction that puts the vehicle into a zone stops it in the cycle that accepts it", "[estimate_faults]")
{
  auto simulation = f150_on_a_straight(true);
  REQUIRE(simulation.add_gnss_fault(jump_of(1.5, 60.0, simulation.time())));

  while (simulation.time() < fault_at + 6.0 and simulation.last_estimate()->position_resets == 0) { simulation.step(); }

  REQUIRE(simulation.last_estimate()->position_resets == 1);
  CHECK(simulation.guidance().status().zone_breach == costmap::ZoneKind::keep_out);
  CHECK(simulation.guidance().status().urgent_stop);
}

TEST_CASE("With its IMU silent on an upward slope, the vehicle brakes to a stop from any speed", "[estimate_faults]")
{
  for (const double silent_at : { 2.2, 2.6, 3.0, 4.0, 10.0 }) {
    CAPTURE(silent_at);
    auto settings = shipped::settings();
    settings.vehicle = "f150";
    settings.sensor_set = "rtk";
    settings.terrain = "incline";
    auto simulation = std::get<app::AckermannSimulation>(app::make_simulation(settings, {}));
    simulation.follow_waypoints({ { 0.0, 0.0 }, { 400.0, 0.0 } }, control::PathClosure::open);
    while (simulation.time() < silent_at) { simulation.step(); }
    simulation.set_silent_sensors({ VehicleSensor::imu });
    while (simulation.time() < silent_at + 0.5) { simulation.step(); }
    const double speed_at_loss = simulation.plant().state().speed;

    double fastest = 0.0;
    while (simulation.time() < silent_at + 12.0) {
      simulation.step();
      fastest = std::max(fastest, simulation.plant().state().speed);
    }

    CHECK(simulation.guidance().status().emergency_stop_cause == control::EmergencyStopCause::state_lost);
    CHECK(std::holds_alternative<control::Holding>(simulation.guidance().status().motion));
    // The change from the drive to the brakes takes about 0.2 s.
    CHECK(fastest < speed_at_loss + 0.2);
    CHECK(std::abs(simulation.plant().state().speed) < 0.05);
  }
}

TEST_CASE("With its IMU silent, the vehicle stops by the emergency stop and stays there", "[estimate_faults]")
{
  auto simulation = f150_on_a_straight();
  simulation.set_silent_sensors({ VehicleSensor::imu });

  (void)drive_on(simulation, 6.0);

  const auto& status = simulation.guidance().status();
  CHECK(status.emergency_stop_cause == control::EmergencyStopCause::state_lost);
  CHECK(std::abs(simulation.plant().state().speed) < 0.05);
  CHECK(std::abs(simulation.plant().state().y) < 0.5);
}

TEST_CASE("When the IMU speaks again during the emergency stop, the vehicle stays stopped until the release",
  "[estimate_faults]")
{
  auto usual = f150_at_the_start();
  const double usual_load = highest_load(usual, 15.0);
  // The vehicle still rolls after 2.8 s, and it stands after 5 s.
  for (const double silence : { 2.0, 2.8, 5.0 }) {
    CAPTURE(silence);
    auto simulation = f150_on_a_straight();
    simulation.set_silent_sensors({ VehicleSensor::imu });
    (void)drive_on(simulation, silence);
    const double speed_at_return = simulation.plant().state().speed;
    simulation.set_silent_sensors({});

    double fastest = 0.0;
    const double end = simulation.time() + 6.0;
    while (simulation.time() < end) {
      simulation.step();
      fastest = std::max(fastest, simulation.plant().state().speed);
    }
    CHECK(fastest < speed_at_return + 0.1);
    CHECK(std::abs(simulation.plant().state().speed) < 0.05);
    CHECK(simulation.last_estimate()->state.speed == Approx(0.0).margin(0.1));

    simulation.release_emergency_stop();
    simulation.set_gear(control::Gear::drive);
    const double load = highest_load(simulation, 15.0);
    CAPTURE(usual_load);
    CHECK(load < usual_load + 0.3);
    CHECK(simulation.plant().state().speed > 5.0);
    CHECK(std::abs(simulation.plant().state().y) < 0.5);
  }
}

TEST_CASE("When a correction moves the vehicle in map, the ground stays in its place in odom", "[estimate_faults][odom]")
{
  auto simulation = f150_on_a_straight();
  (void)drive_on(simulation, 0.5);
  const auto odom_before = *simulation.odom_on_ground();
  REQUIRE(simulation.add_gnss_fault(jump_of(1.0, 60.0, simulation.time())));

  (void)drive_on(simulation, 4.0);

  REQUIRE(simulation.last_estimate()->odom_to_map.translation.norm() == Approx(1.0).margin(0.1));
  const auto place = simulation.plant().state();
  const Eigen::Vector2d here{ place.x, place.y };
  const auto odom_now = *simulation.odom_on_ground();
  CHECK((odom_now.apply(here) - odom_before.apply(here)).norm() < 0.15);
}

TEST_CASE("When the navigation filter stops, the switch to the filter of the autopilot does not jerk the vehicle",
  "[estimate_faults][estimate_switch]")
{
  auto undisturbed = f150_on_a_straight();
  const auto without = drive_on(undisturbed, 10.0);
  auto simulation = f150_on_a_straight();
  simulation.set_silent_sensors({ VehicleSensor::navigation_filter });

  const auto with = drive_on(simulation, 10.0);

  CHECK(simulation.uses_backup_filter());
  CHECK_FALSE(simulation.guidance().status().emergency_stopped);
  CHECK(with.most_lateral_acceleration < without.most_lateral_acceleration + 0.6);
  CHECK(with.most_offset < 0.5);
}
