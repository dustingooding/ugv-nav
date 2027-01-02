#include <algorithm>
#include <cmath>
#include <format>
#include <iostream>
#include <limits>
#include <string>
#include <variant>
#include <vector>

#include <catch2/catch_test_macros.hpp>

#include "control/latest_value_adapter.hpp"
#include "estimation/state_estimator.hpp"
#include "estimate_quality.hpp"
#include "recorded_drive.hpp"
#include "recorded_sensors.hpp"
#include "shipped_vehicles.hpp"

namespace {

using recorded::Drive;
using recorded::Quality;
using recorded::QualityMeter;

struct Comparison
{
  Quality estimator;
  Quality latest_value;
};

// Drives the sensors of a set over the recorded drive, and gives their readings to the estimator and to the
// latest-value adapter as they arrive.
auto replay(const Drive& drive, const control::SensorSet& sensors, std::uint32_t seed) -> Comparison
{
  recorded::Sensors readings{ drive, sensors, seed };
  estimation::StateEstimator estimator{ estimation::state_estimator_params(
    sensors, drive.imu_mount, drive.antenna, drive.suspension, drive.slip) };
  control::LatestValueAdapter adapter{ drive.antenna };
  QualityMeter estimator_meter{ drive };
  QualityMeter adapter_meter{ drive };
  constexpr std::size_t steps_per_check{ 10 };

  for (std::size_t step = 0; step < drive.moments.size(); ++step) {
    const auto& moment = drive.moments[step];
    const auto [now, heading, wheel_speed, fixes, imu] = readings.update(moment);
    if (heading) { estimator.receive_compass(*heading, moment.drive_fraction); }
    estimator.receive_wheel_speed(wheel_speed);
    for (const auto& fix : fixes) {
      estimator.receive(fix.value, fix.arrives_at);
      adapter.receive(fix.value);
    }
    for (const auto& reading : imu) { estimator.receive(reading.value, reading.arrives_at); }

    if (step % steps_per_check != 0) { continue; }
    if (const auto estimate = estimator.estimate()) { estimator_meter.add(*estimate, now); }
    if (not heading) { continue; }
    if (const auto estimate = adapter.estimate(*heading, moment.motion.angular_rate.z())) {
      adapter_meter.add(*estimate, now);
    }
  }
  return { .estimator = estimator_meter.quality(), .latest_value = adapter_meter.quality() };
}

auto compare(const Drive& drive, const std::string& sensor_set) -> Comparison
{
  constexpr std::uint32_t runs{ 8 };
  auto settings = app::load_settings({ .root = app::shipped_config_root(), .overlays = {}, .assignments = {} });
  settings.sensor_set = sensor_set;
  const auto sensors = app::active_sensor_set(settings);
  std::vector<Quality> estimator;
  std::vector<Quality> latest_value;
  for (std::uint32_t run = 0; run < runs; ++run) {
    const auto comparison = replay(drive, sensors, 7 + 97 * run);
    estimator.push_back(comparison.estimator);
    latest_value.push_back(comparison.latest_value);
  }
  return { .estimator = mean_of(estimator), .latest_value = mean_of(latest_value) };
}

void check_estimator(const std::string& vehicle, const std::string& terrain, const std::string& surface)
{
  const auto drive =
    recorded::record({ .vehicle = vehicle, .scenario = "s_curve", .terrain = terrain, .surface = surface });
  for (const std::string sensor_set : { "rtk", "rtk_degraded", "low_cost" }) {
    const auto [estimator, latest_value] = compare(drive, sensor_set);
    INFO(sensor_set << "\n  estimator:    " << describe(estimator) << "\n  latest value: " << describe(latest_value));
    // It starts while the vehicle still stands.
    CHECK(estimator.start < recorded::rest_time);
    // The errors are those of a true covariance, with room for the few runs and for the errors that it has no state for.
    CHECK(estimator.pose_ratio < 4.5);
    CHECK(estimator.speed_ratio < 1.5);
    CHECK(estimator.slope_ratio < 3.0);
    CHECK(estimator.error.grade < 0.015);
    CHECK(estimator.error.position < 1.1 * latest_value.error.position);
    CHECK(estimator.error.yaw < 0.5 * latest_value.error.yaw);
    CHECK(estimator.error.speed < 0.5 * latest_value.error.speed);
  }
}

}// namespace

TEST_CASE("Recorded drive: the estimator is true to its covariance on the F-150 on flat ground", "[recorded_drive]")
{
  check_estimator("f150", "flat", "dry");
}

TEST_CASE("Recorded drive: the estimator is true to its covariance on the F-150 on hills", "[recorded_drive]")
{
  check_estimator("f150", "rolling_hills", "dry");
}

TEST_CASE("Recorded drive: the estimator is true to its covariance on the X-Maxx on flat ground", "[recorded_drive]")
{
  check_estimator("x_maxx", "flat", "dry");
}

TEST_CASE("Recorded drive: the estimator is true to its covariance on the X-Maxx on hills", "[recorded_drive]")
{
  check_estimator("x_maxx", "rolling_hills", "dry");
}

TEST_CASE("Recorded drive: the estimator is true to its covariance on the Warthog on hills", "[recorded_drive]")
{
  check_estimator("warthog", "rolling_hills", "dry");
}

TEST_CASE("Recorded drive: the estimator is true to its covariance on the Warthog on ice", "[recorded_drive]")
{
  check_estimator("warthog", "flat", "ice");
}

namespace {

// The same course at the speed of reverse, with the nose ahead and with the tail ahead: in reverse, the estimator is true
// to its covariance, and it is as close to the truth as forward.
void check_estimator_in_reverse(const std::string& vehicle, const std::string& terrain, const std::string& surface)
{
  const auto& vehicles = shipped::settings().vehicles;
  const double speed = std::visit([](const auto& setup) { return setup.plant.longitudinal.max_reverse_speed; },
    vehicles.at(vehicle).setup);
  recorded::DriveRequest request{
    .vehicle = vehicle, .scenario = "s_curve", .terrain = terrain, .surface = surface, .cruise_speed = speed
  };
  const auto forward = recorded::record(request);
  request.direction = control::TravelDirection::reverse;
  const auto reverse = recorded::record(request);
  const auto& last = reverse.moments.back().state;
  const auto& first = reverse.moments.front().state;
  REQUIRE(std::hypot(last.x - first.x, last.y - first.y) > 10.0);
  for (const std::string sensor_set : { "rtk", "rtk_degraded", "low_cost" }) {
    const auto ahead = compare(forward, sensor_set).estimator;
    const auto back = compare(reverse, sensor_set).estimator;
    INFO(sensor_set << "\n  forward: " << describe(ahead) << "\n  reverse: " << describe(back));
    CHECK(back.start < recorded::rest_time);
    CHECK(back.pose_ratio < 4.5);
    CHECK(back.speed_ratio < 1.5);
    CHECK(back.slope_ratio < 3.0);
    CHECK(back.error.position < 1.1 * ahead.error.position);
    // The covariance states the error of the heading. It is a few mrad, and changes with the run more than the others.
    CHECK(back.error.yaw < 1.6 * ahead.error.yaw);
    CHECK(back.error.trend < 0.0025);
    CHECK(back.error.speed < 1.1 * ahead.error.speed);
  }
}

}// namespace

TEST_CASE("Recorded drive: in reverse, the estimator is as good as forward on the F-150", "[recorded_drive][reverse]")
{
  check_estimator_in_reverse("f150", "flat", "dry");
  check_estimator_in_reverse("f150", "rolling_hills", "dry");
}

TEST_CASE("Recorded drive: in reverse, the estimator is as good as forward on the X-Maxx", "[recorded_drive][reverse]")
{
  check_estimator_in_reverse("x_maxx", "flat", "dry");
  check_estimator_in_reverse("x_maxx", "rolling_hills", "dry");
}

TEST_CASE("Recorded drive: in reverse, the estimator is as good as forward on the Warthog", "[recorded_drive][reverse]")
{
  check_estimator_in_reverse("warthog", "rolling_hills", "dry");
}

namespace {

// The suspension of the vehicle deflects by `true_over_modeled` times what the estimator takes.
void check_slope_with_wrong_suspension(const recorded::DriveRequest& request, double true_over_modeled)
{
  auto drive = recorded::record(request);
  drive.suspension.pitch_gradient /= true_over_modeled;
  drive.suspension.roll_gradient /= true_over_modeled;
  for (const std::string sensor_set : { "rtk", "rtk_degraded", "low_cost" }) {
    const auto estimator = compare(drive, sensor_set).estimator;
    INFO(sensor_set << "\n  " << describe(estimator));
    CHECK(estimator.error.grade < 0.015);
    CHECK(estimator.slope_ratio < 3.0);
  }
}

struct Outage
{
  double start{ 20.0 };// [s]
  double end{ 50.0 };// [s]
};

// The quality of the estimator during a GNSS outage, with the aid of the wheel speed or without it. In both
// cases the wheel speed shows whether the vehicle stands still. The slide flag is that of the recorded controller.
auto outage_quality(const Drive& drive, const std::string& sensor_set, bool wheels_aid, const Outage& outage = {})
  -> Quality
{
  constexpr std::uint32_t runs{ 8 };
  auto settings = app::load_settings({ .root = app::shipped_config_root(), .overlays = {}, .assignments = {} });
  settings.sensor_set = sensor_set;
  const auto sensors = app::active_sensor_set(settings);
  auto params =
    estimation::state_estimator_params(sensors, drive.imu_mount, drive.antenna, drive.suspension, drive.slip);
  if (not wheels_aid) { params.filter.wheel_aid_after = std::numeric_limits<double>::infinity(); }
  std::vector<Quality> qualities;
  for (std::uint32_t run = 0; run < runs; ++run) {
    recorded::Sensors readings{ drive, sensors, 7 + 97 * run };
    readings.add_fault({ .kind = sim::GnssFaultKind::outage, .start = outage.start, .end = outage.end });
    estimation::StateEstimator estimator{ params };
    QualityMeter meter{ drive };
    for (const auto& moment : drive.moments) {
      const auto arrivals = readings.update(moment);
      if (arrivals.now >= outage.end) { break; }
      if (arrivals.heading) { estimator.receive_compass(*arrivals.heading, moment.drive_fraction); }
      estimator.set_sliding(moment.sliding);
      estimator.receive_wheel_speed(arrivals.wheel_speed);
      for (const auto& fix : arrivals.fixes) { estimator.receive(fix.value, fix.arrives_at); }
      for (const auto& reading : arrivals.imu) { estimator.receive(reading.value, reading.arrives_at); }
      const auto estimate = estimator.estimate();
      if (estimate and arrivals.now >= outage.start) { meter.add(*estimate, arrivals.now); }
    }
    qualities.push_back(meter.quality());
  }
  return recorded::mean_of(qualities);
}

// On ground that grips, the wheels make the speed much better, and the estimate stays true to its covariance.
void check_outage_with_grip(const recorded::DriveRequest& request)
{
  const auto drive = recorded::record(request);
  for (const std::string sensor_set : { "rtk", "rtk_degraded", "low_cost" }) {
    const auto with = outage_quality(drive, sensor_set, true);
    const auto without = outage_quality(drive, sensor_set, false);
    INFO(sensor_set << "\n  with the wheels:    " << describe(with) << "\n  without the wheels: " << describe(without));
    CHECK(with.error.speed < 0.7 * without.error.speed);
    CHECK(with.error.position < 1.1 * without.error.position);
    CHECK(with.pose_ratio < 4.5);
    CHECK(with.speed_ratio < 2.0);
  }
}

// On slippery ground the wheels show little of the speed. They must not make the estimate worse, and the speed stays as
// true to its covariance as on ground that grips.
void check_outage_with_slip(const recorded::DriveRequest& request)
{
  const auto drive = recorded::record(request);
  for (const std::string sensor_set : { "rtk", "rtk_degraded", "low_cost" }) {
    const auto with = outage_quality(drive, sensor_set, true);
    const auto without = outage_quality(drive, sensor_set, false);
    INFO(sensor_set << "\n  with the wheels:    " << describe(with) << "\n  without the wheels: " << describe(without));
    CHECK(with.error.speed < 1.1 * without.error.speed);
    CHECK(with.error.position < 1.1 * without.error.position);
    CHECK(with.pose_ratio < 1.1 * without.pose_ratio);
    CHECK(with.speed_ratio < std::max(2.0, 1.1 * without.speed_ratio));
  }
}

}// namespace

TEST_CASE("Recorded drive: the slope is true to its covariance with a suspension softer than modeled",
  "[recorded_drive][slope]")
{
  check_slope_with_wrong_suspension({ .vehicle = "x_maxx", .scenario = "s_curve", .terrain = "rolling_hills" }, 1.4);
}

TEST_CASE("Recorded drive: the slope is true to its covariance with a suspension stiffer than modeled",
  "[recorded_drive][slope]")
{
  check_slope_with_wrong_suspension({ .vehicle = "x_maxx", .scenario = "s_curve", .terrain = "rolling_hills" }, 0.7);
}

TEST_CASE("Recorded drive: in a GNSS outage the wheels hold the speed of the F-150", "[recorded_drive][outage]")
{
  check_outage_with_grip({ .vehicle = "f150", .scenario = "s_curve", .terrain = "flat", .surface = "dry" });
}

TEST_CASE("Recorded drive: in a GNSS outage the wheels hold the speed of the X-Maxx on hills",
  "[recorded_drive][outage]")
{
  check_outage_with_grip({ .vehicle = "x_maxx", .scenario = "s_curve", .terrain = "rolling_hills", .surface = "dry" });
}

TEST_CASE("Recorded drive: in a GNSS outage the wheels hold the speed of a truck that backs up",
  "[recorded_drive][outage][reverse]")
{
  constexpr auto reverse = control::TravelDirection::reverse;
  check_outage_with_grip({ .vehicle = "f150", .scenario = "s_curve", .direction = reverse });
  check_outage_with_grip(
    { .vehicle = "x_maxx", .scenario = "s_curve", .terrain = "rolling_hills", .direction = reverse });
}

TEST_CASE("Recorded drive: in a GNSS outage the wheels hold the speed of the Warthog", "[recorded_drive][outage]")
{
  check_outage_with_grip({ .vehicle = "warthog", .scenario = "s_curve", .terrain = "flat", .surface = "dry" });
}

namespace {

// The estimate stays true to its covariance in a long outage, also when the outage starts before the heading and the
// biases are well known. The vehicle starts to drive after recorded::rest_time.
void check_long_outages(const recorded::DriveRequest& request)
{
  const auto drive = recorded::record(request);
  for (const std::string sensor_set : { "rtk", "rtk_degraded", "low_cost" }) {
    for (const double start : { 3.0, 5.0, 10.0, 20.0 }) {
      const auto quality = outage_quality(drive, sensor_set, true, { .start = start, .end = request.duration });
      INFO(request.vehicle << " " << sensor_set << ", no fix from " << start << " s\n  " << describe(quality));
      CHECK(quality.pose_ratio < 4.5);
      CHECK(quality.speed_ratio < 2.0);
      CHECK(quality.worst_ratio < 4.0);
    }
  }
}

}// namespace

TEST_CASE("Recorded drive: the F-150 knows how wrong it is in a long GNSS outage", "[recorded_drive][long_outage]")
{
  check_long_outages({ .vehicle = "f150", .scenario = "circuit", .duration = 80.0 });
}

TEST_CASE("Recorded drive: the X-Maxx knows how wrong it is in a long GNSS outage", "[recorded_drive][long_outage]")
{
  check_long_outages({ .vehicle = "x_maxx", .scenario = "circuit", .duration = 80.0 });
}

TEST_CASE("Recorded drive: the Warthog knows how wrong it is in a long GNSS outage", "[recorded_drive][long_outage]")
{
  check_long_outages({ .vehicle = "warthog", .scenario = "circuit", .duration = 80.0 });
}

TEST_CASE("Recorded drive: in a GNSS outage the slipping wheels of a slalom on ice do not spoil the speed",
  "[recorded_drive][outage]")
{
  check_outage_with_slip({ .vehicle = "warthog", .scenario = "slalom", .terrain = "flat", .surface = "ice" });
}

TEST_CASE("Recorded drive: in a GNSS outage the slipping wheels of a slalom on mud do not spoil the speed",
  "[recorded_drive][outage]")
{
  check_outage_with_slip({ .vehicle = "warthog", .scenario = "slalom", .terrain = "flat", .surface = "mud" });
}

namespace {

// Prints the errors of the estimator and of the latest-value adapter.
void report(const std::string& vehicle)
{
  for (const std::string ground : { "flat", "rolling_hills", "crater" }) {
    const auto drive = recorded::record({ .vehicle = vehicle, .scenario = "s_curve", .terrain = ground });
    for (const std::string sensor_set : { "rtk", "rtk_degraded", "low_cost" }) {
      const auto [estimator, latest_value] = compare(drive, sensor_set);
      std::cout << std::format("{} {} {}\n  estimator:    {}\n  latest value: {}\n",
        vehicle,
        ground,
        sensor_set,
        describe(estimator),
        describe(latest_value));
    }
  }
}

}// namespace

// Run them with the tag [report].
TEST_CASE("Recorded drive: report of the F-150", "[.][report]") { report("f150"); }

TEST_CASE("Recorded drive: report of the X-Maxx", "[.][report]") { report("x_maxx"); }

TEST_CASE("Recorded drive: report of the Warthog", "[.][report]") { report("warthog"); }
