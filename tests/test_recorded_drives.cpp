#include <algorithm>
#include <cmath>
#include <format>
#include <iostream>
#include <string>
#include <vector>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include "control/angles.hpp"
#include "control/latest_value_adapter.hpp"
#include "estimation/state_estimator.hpp"
#include "recorded_drive.hpp"
#include "sim/gnss_receiver.hpp"
#include "sim/imu_unit.hpp"
#include "sim/scalar_sensor.hpp"

namespace {

using recorded::Drive;

// [s] From here on the vehicle has driven far enough for the heading to be aligned.
constexpr double aligned_time{ 10.0 };

struct Errors
{
  double position{};// [m]
  double yaw{};// [rad]
  double speed{};// [m/s]
};

// The root mean square errors after aligned_time, and the mean normalized errors since the start.
struct Quality
{
  double start{};// [s] the time of the first estimate
  Errors error;
  double pose_ratio{};// 3 for a true covariance
  double speed_ratio{};// 1 for a true covariance
};

class QualityMeter
{
public:
  explicit QualityMeter(const Drive& drive) : drive_{ drive } {}

  void add(const control::StateEstimate& estimate, double now)
  {
    const auto truth = truth_at(estimate.valid_at);
    const Eigen::Vector3d pose_error{ estimate.state.x - truth.x,
      estimate.state.y - truth.y,
      control::wrap_angle(estimate.state.yaw - truth.yaw) };
    const double speed_error = estimate.state.speed - truth.speed;
    if (count_ == 0) { sum_.start = now; }
    ++count_;
    sum_.pose_ratio += pose_error.dot(estimate.pose_covariance.ldlt().solve(pose_error));
    sum_.speed_ratio += speed_error * speed_error / estimate.speed_variance;
    if (now < aligned_time) { return; }
    ++aligned_count_;
    sum_.error.position += pose_error.head<2>().squaredNorm();
    sum_.error.yaw += pose_error.z() * pose_error.z();
    sum_.error.speed += speed_error * speed_error;
  }

  [[nodiscard]] auto quality() const -> Quality
  {
    const auto root = [&](double sum) { return std::sqrt(sum / aligned_count_); };
    return { .start = sum_.start,
      .error = { .position = root(sum_.error.position), .yaw = root(sum_.error.yaw), .speed = root(sum_.error.speed) },
      .pose_ratio = sum_.pose_ratio / count_,
      .speed_ratio = sum_.speed_ratio / count_ };
  }

private:
  [[nodiscard]] auto truth_at(double time) -> control::VehicleState
  {
    const auto& moments = drive_.moments;
    while (index_ + 2 < moments.size() and moments[index_ + 1].motion.time <= time) { ++index_; }
    while (index_ > 0 and moments[index_].motion.time > time) { --index_; }
    const auto& before = moments[index_];
    const auto& after = moments[index_ + 1];
    const double part = (time - before.motion.time) / (after.motion.time - before.motion.time);
    return { .x = std::lerp(before.state.x, after.state.x, part),
      .y = std::lerp(before.state.y, after.state.y, part),
      .yaw = before.state.yaw + part * control::wrap_angle(after.state.yaw - before.state.yaw),
      .speed = std::lerp(before.state.speed, after.state.speed, part) };
  }

  const Drive& drive_;
  std::size_t index_{};
  Quality sum_;
  int count_{};
  int aligned_count_{};
};

struct Comparison
{
  Quality estimator;
  Quality latest_value;
};

// Drives the sensors of a set over the recorded drive, and gives their readings to the estimator and to the
// latest-value adapter as they arrive.
auto replay(const Drive& drive, const control::SensorSet& sensors, std::uint32_t seed) -> Comparison
{
  sim::ImuUnit imu{ sensors.imu, drive.imu_mount, seed };
  sim::GnssReceiver gnss{ sensors.gnss, drive.antenna, seed + 1000 };
  sim::ScalarSensor compass{ sensors.compass.timing, sensors.compass.heading, seed + 2000 };
  sim::ScalarSensor wheels{ sensors.wheel_speed.timing, sensors.wheel_speed.speed, seed + 3000 };
  estimation::StateEstimator estimator{ estimation::state_estimator_params(sensors, drive.imu_mount, drive.antenna) };
  control::LatestValueAdapter adapter{ drive.antenna };
  QualityMeter estimator_meter{ drive };
  QualityMeter adapter_meter{ drive };
  constexpr std::size_t steps_per_check{ 10 };

  for (std::size_t step = 0; step < drive.moments.size(); ++step) {
    const auto& moment = drive.moments[step];
    const double now = moment.motion.time;
    imu.update(moment.motion);
    gnss.update(moment.motion);
    compass.update(sim::compass_heading(moment.state.yaw, sensors.compass.drive_coupling, moment.drive_fraction), now);
    wheels.update(sim::motor_wheel_speed(sensors.wheel_speed, moment.wheel_speed), now);

    const auto heading = compass.latest(now);
    if (heading) { estimator.receive_compass(*heading, moment.drive_fraction); }
    auto wheel_speed = wheels.latest(now);
    if (wheel_speed and std::abs(wheel_speed->value) < sensors.wheel_speed.min_speed) { wheel_speed.reset(); }
    estimator.receive_wheel_speed(wheel_speed);
    for (const auto& fix : gnss.arrivals(now)) {
      estimator.receive(fix.value, fix.arrives_at);
      adapter.receive(fix.value);
    }
    for (const auto& reading : imu.arrivals(now)) { estimator.receive(reading.value, reading.arrives_at); }

    if (step % steps_per_check != 0) { continue; }
    if (const auto estimate = estimator.estimate()) { estimator_meter.add(*estimate, now); }
    if (not heading) { continue; }
    if (const auto estimate = adapter.estimate(*heading, moment.motion.angular_rate.z())) {
      adapter_meter.add(*estimate, now);
    }
  }
  return { .estimator = estimator_meter.quality(), .latest_value = adapter_meter.quality() };
}

auto mean_of(const std::vector<Quality>& runs) -> Quality
{
  Quality mean;
  const auto count = static_cast<double>(runs.size());
  for (const auto& run : runs) {
    mean.start = std::max(mean.start, run.start);
    mean.error.position += run.error.position / count;
    mean.error.yaw += run.error.yaw / count;
    mean.error.speed += run.error.speed / count;
    mean.pose_ratio += run.pose_ratio / count;
    mean.speed_ratio += run.speed_ratio / count;
  }
  return mean;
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

auto describe(const Quality& quality) -> std::string
{
  return std::format("position {:.3f} m, yaw {:.4f} rad, speed {:.3f} m/s, normalized {:.1f} and {:.2f}",
    quality.error.position,
    quality.error.yaw,
    quality.error.speed,
    quality.pose_ratio,
    quality.speed_ratio);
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

// Prints the errors of the estimator and of the latest-value adapter. Run it with the tag [report].
TEST_CASE("Recorded drive: report", "[.][report]")
{
  const auto vehicle = GENERATE(as<std::string>{}, "f150", "x_maxx", "warthog");
  const auto ground = GENERATE(as<std::string>{}, "flat", "rolling_hills", "crater");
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
