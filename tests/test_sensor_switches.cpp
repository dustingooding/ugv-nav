#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <stdexcept>
#include <string>
#include <variant>

#include "app/app_settings.hpp"
#include "app/sensor_switches.hpp"
#include "shipped_vehicles.hpp"

using sim::VehicleSensor;

namespace {
constexpr double before_fault{ 10.0 };// [s] the vehicle drives

auto f150_with(const std::string& sensor_set) -> app::AckermannSimulation
{
  auto settings = shipped::settings();
  settings.vehicle = "f150";
  settings.sensor_set = sensor_set;
  auto simulation = std::get<app::AckermannSimulation>(app::make_simulation(settings, {}));
  simulation.command_heading_speed({ .heading = 0.0, .speed = 5.0 });
  return simulation;
}

template<typename Simulation> void run_for(Simulation& simulation, double duration)
{
  const double end = simulation.time() + duration;
  while (simulation.time() < end) { simulation.step(); }
}

// The least speed after the sensor falls silent, and the estimate at the end.
struct AfterFault
{
  double least_speed{ 1e9 };
  control::StateEstimate estimate;
  double age{};// [s] of the estimate
};

auto drive_without(const std::string& sensor_set, VehicleSensor sensor, double duration) -> AfterFault
{
  auto simulation = f150_with(sensor_set);
  run_for(simulation, before_fault);
  simulation.set_silent_sensors({ sensor });
  AfterFault after;
  const double end = simulation.time() + duration;
  while (simulation.time() < end) {
    simulation.step();
    after.least_speed = std::min(after.least_speed, simulation.plant().state().speed);
  }
  after.estimate = *simulation.last_estimate();
  after.age = simulation.time() - after.estimate.valid_at;
  return after;
}
}// namespace

TEST_CASE("With the GNSS receiver silent, the vehicle drives on and its wheels aid the speed", "[sensor_switches]")
{
  const auto after = drive_without("rtk", VehicleSensor::gnss, 5.0);

  CHECK(after.least_speed > 3.0);
  CHECK(after.estimate.wheels_aid);
  CHECK(after.age < 0.2);
}

TEST_CASE("With the GNSS receiver and the wheel speed silent, nothing aids the speed", "[sensor_switches]")
{
  auto simulation = f150_with("rtk");
  run_for(simulation, before_fault);
  simulation.set_silent_sensors({ VehicleSensor::gnss, VehicleSensor::wheel_speed });
  run_for(simulation, 5.0);

  CHECK_FALSE(simulation.last_estimate()->wheels_aid);
}

TEST_CASE("A GNSS receiver that speaks again aids the estimate again", "[sensor_switches]")
{
  auto simulation = f150_with("rtk");
  run_for(simulation, before_fault);
  simulation.set_silent_sensors({ VehicleSensor::gnss });
  run_for(simulation, 5.0);
  const double uncertain = simulation.last_estimate()->pose_covariance(0, 0);
  simulation.set_silent_sensors({});
  run_for(simulation, 2.0);

  CHECK_FALSE(simulation.last_estimate()->wheels_aid);
  CHECK(simulation.last_estimate()->pose_covariance(0, 0) < 0.5 * uncertain);
}

TEST_CASE("With the compass silent, the heading becomes less certain", "[sensor_switches]")
{
  auto with = f150_with("rtk");
  run_for(with, before_fault + 20.0);
  const auto without = drive_without("rtk", VehicleSensor::compass, 20.0);

  CHECK(without.estimate.pose_covariance(2, 2) > with.last_estimate()->pose_covariance(2, 2));
}

TEST_CASE("With the IMU silent, the estimate stays at its last time", "[sensor_switches]")
{
  CHECK(drive_without("rtk", VehicleSensor::imu, 5.0).age > 4.5);
}

TEST_CASE("Without the wheel speed, the steering angle and the drive, the vehicle drives and learns less of the grip",
  "[sensor_switches]")
{
  auto with = f150_with("perfect");
  auto without = f150_with("perfect");
  without.set_silent_sensors({ VehicleSensor::wheel_speed, VehicleSensor::steering, VehicleSensor::drive });
  run_for(with, before_fault);
  run_for(without, before_fault);

  CHECK(without.plant().state().speed > 3.0);
  CHECK(*without.ground().grip < *with.ground().grip);
}

TEST_CASE("The truth provider has no GNSS receiver and no compass to silence", "[sensor_switches]")
{
  const auto perfect = f150_with("perfect");
  const auto rtk = f150_with("rtk");

  CHECK_FALSE(perfect.has_sensor(VehicleSensor::gnss));
  CHECK_FALSE(perfect.has_sensor(VehicleSensor::compass));
  CHECK(perfect.has_sensor(VehicleSensor::wheel_speed));
  CHECK(rtk.has_sensor(VehicleSensor::gnss));
  CHECK(rtk.has_sensor(VehicleSensor::compass));
}

TEST_CASE("Another sensor set on a moving vehicle stops it for a moment and is no emergency", "[sensor_switches]")
{
  auto simulation = f150_with("rtk");
  run_for(simulation, before_fault);
  auto settings = shipped::settings();
  settings.vehicle = "f150";
  settings.sensor_set = "rtk_degraded";
  app::apply_settings(simulation, settings);
  run_for(simulation, 20.0);

  CHECK_FALSE(simulation.guidance().status().emergency_stopped);
  CHECK(simulation.plant().state().speed > 3.0);
}

TEST_CASE("The estimate in the telemetry has its place, its covariance and what became of the fixes",
  "[sensor_switches]")
{
  auto f150 = f150_with("rtk");
  run_for(f150, before_fault);
  REQUIRE(f150.add_gnss_fault({ .kind = sim::GnssFaultKind::jump, .jump = { 0.0, 3.0 }, .start = f150.time() }));
  run_for(f150, 1.0);
  const auto expected = *f150.last_estimate();
  const app::AnySimulation simulation{ std::move(f150) };

  const auto estimate = app::estimate_to_json(simulation);

  CHECK(estimate.at("x") == expected.state.x);
  CHECK(estimate.at("y") == expected.state.y);
  CHECK(estimate.at("position_covariance").at(1) == expected.pose_covariance(0, 1));
  CHECK(estimate.at("rejected_fixes").get<int>() > 5);
  CHECK(estimate.at("position_resets") == 0);
}

TEST_CASE("A silent sensor stays silent after a reset", "[sensor_switches]")
{
  auto simulation = f150_with("rtk");
  simulation.set_silent_sensors({ VehicleSensor::wheel_speed });
  simulation.reset({});

  CHECK(simulation.config().silent_sensors.contains(VehicleSensor::wheel_speed));
}

TEST_CASE("A switched sensor stays silent when another vehicle takes over", "[sensor_switches]")
{
  auto settings = shipped::settings();
  settings.vehicle = "f150";
  settings.sensor_set = "rtk";
  auto simulation = app::make_simulation(settings, {});
  app::switch_sensor(simulation, settings, "gnss", false);
  settings.vehicle = "warthog";
  simulation = app::make_simulation(settings, {});

  const auto sensors = app::sensors_to_json(simulation);
  CHECK(sensors.at("gnss").at("available") == true);
  CHECK(sensors.at("gnss").at("on") == false);
  CHECK(sensors.at("imu").at("on") == true);

  app::switch_sensor(simulation, settings, "gnss", true);
  CHECK(app::sensors_to_json(simulation).at("gnss").at("on") == true);
}

TEST_CASE("The switches refuse an unknown sensor and one that the vehicle does not have", "[sensor_switches]")
{
  auto settings = shipped::settings();
  settings.sensor_set = "perfect";
  auto simulation = app::make_simulation(settings, {});

  CHECK_THROWS_AS(app::switch_sensor(simulation, settings, "sonar", false), std::invalid_argument);
  CHECK_THROWS_AS(app::switch_sensor(simulation, settings, "gnss", false), std::invalid_argument);
  CHECK(settings.simulation.silent_sensors.empty());
}

TEST_CASE("Behind an autopilot no sensor can be switched", "[sensor_switches]")
{
  auto settings = shipped::settings();
  settings.vehicle = "x_maxx";
  app::active_ackermann_setup(settings).drive.kind = app::AckermannDrive::guided;
  const auto simulation = app::make_simulation(settings, {});

  for (const auto& sensor : app::sensors_to_json(simulation)) { CHECK(sensor.at("available") == false); }
}

TEST_CASE("When the navigation filter stops, the vehicle drives on with the filter of the autopilot", "[sensor_switches]")
{
  const auto after = drive_without("rtk", VehicleSensor::navigation_filter, 10.0);

  CHECK(after.least_speed > 2.0);
  CHECK(after.estimate.state.speed < 3.0);
  CHECK(after.estimate.position_source == control::PositionSource::external_filter);
  CHECK(after.age < 0.1);
}

TEST_CASE("The vehicle takes its navigation filter back when it stands and the filter works again", "[sensor_switches]")
{
  auto simulation = f150_with("rtk");
  run_for(simulation, before_fault);
  simulation.set_silent_sensors({ VehicleSensor::navigation_filter });
  run_for(simulation, 2.0);
  REQUIRE(simulation.uses_backup_filter());

  simulation.set_silent_sensors({});
  run_for(simulation, 3.0);
  CHECK(simulation.uses_backup_filter());
  simulation.set_gear(control::Gear::park);
  run_for(simulation, 10.0);

  CHECK_FALSE(simulation.uses_backup_filter());
}

TEST_CASE("When the navigation filter stops in a GNSS outage, the vehicle stops", "[sensor_switches]")
{
  auto simulation = f150_with("rtk");
  run_for(simulation, before_fault);
  simulation.set_silent_sensors({ VehicleSensor::gnss });
  run_for(simulation, 3.0);

  simulation.set_silent_sensors({ VehicleSensor::gnss, VehicleSensor::navigation_filter });
  run_for(simulation, 6.0);

  CHECK_FALSE(simulation.uses_backup_filter());
  CHECK(simulation.guidance().status().emergency_stopped);
}
