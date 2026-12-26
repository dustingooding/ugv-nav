#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <optional>

#include "estimation/state_estimator.hpp"
#include "synthetic_drive.hpp"

using Catch::Approx;

namespace {

using namespace synthetic;

constexpr double imu_latency{ 0.002 };
constexpr double fix_latency{ 0.05 };
constexpr double receiver_clock_offset{ 18.0 };// [s] the clock of the receiver is ahead of the local clock
constexpr double leave_time{ 3.0 };

// A vehicle that stands until leave_time and then drives off with bends.
auto leaving() -> Drive
{
  const auto driving = [](double time) { return std::max(0.0, time - leave_time); };
  return { .yaw = [=](double time) { return 0.7 + 0.6 * (1.0 - std::cos(0.4 * driving(time))); },
    .pitch = [](double) { return 0.05; },
    .speed = [=](double time) { return std::min(4.0, 0.8 * driving(time)); } };
}

auto estimator_params() -> estimation::StateEstimatorParams
{
  return { .filter = params(),
    .replay = {},
    .imu_clock = { .least_latency = imu_latency },
    .gnss_clock = { .least_latency = fix_latency },
    .standstill = { .wheel_deviation = 0.02 },
    .rolling = {},
    .compass = { .white = params().compass.white, .drive_coupling = 0.05 } };
}

struct Sources
{
  bool fixes{ true };
  bool compass{ true };
  std::optional<double> wheel_speed{};// [m/s] a reading that the wheels give all the time
  bool wheels_roll{ false };// the wheels read the speed of the drive
  double last_fix{ 1e9 };// [s]
  double least_wheel_speed{ 0.0 };// [m/s] with wheels_roll: the wheels give no reading below it
  double slides_until{ -1.0 };// [s]
  double held_until{ 1e9 };// [s] the command holds the vehicle until then
  std::optional<double> fix_velocity_deviation{};// [m/s] that the fixes state, when not the one of the drive
};

// Gives the estimator the readings of a drive, exact but late, in the order of their arrival.
void drive_estimator(estimation::StateEstimator& estimator,
  const Drive& drive,
  double duration,
  const Sources& sources = {})
{
  const Mounts mounts;
  const auto moments = moments_of(drive, duration);
  const auto fix_delay = static_cast<std::size_t>(std::lround(fix_latency / imu_period));
  bool sliding{ false };
  for (std::size_t index = 1; index < moments.size(); ++index) {
    const double now = moments[index].time;
    estimator.set_held(now < sources.held_until);
    if (sources.wheel_speed) {
      estimator.receive_wheel_speed(control::Reading{ .value = *sources.wheel_speed, .measured_at = now });
    }
    if (sources.wheels_roll) {
      const control::Reading reading{ .value = drive.speed(now), .measured_at = now };
      const bool reads = reading.value >= sources.least_wheel_speed;
      estimator.receive_wheel_speed(reads ? std::optional{ reading } : std::nullopt);
    }
    if (const bool slides = now <= sources.slides_until; slides != sliding) {
      estimator.set_sliding(slides);
      sliding = slides;
    }
    if (sources.compass) {
      estimator.receive_compass({ .value = drive.yaw(now), .standard_deviation = 0.035, .measured_at = now }, 0.0);
    }
    const bool fix_comes = sources.fixes and now <= sources.last_fix;
    if (fix_comes and index > fix_delay and (index - fix_delay) % readings_per_fix == 0) {
      auto fix = fix_of(moments[index - fix_delay], drive, mounts);
      fix.stamp += receiver_clock_offset;
      fix.velocity_deviation = sources.fix_velocity_deviation.value_or(fix.velocity_deviation);
      estimator.receive(fix, now);
    }
    estimator.receive(imu_reading(drive, moments[index], mounts), now + imu_latency);
  }
}

}// namespace

TEST_CASE("State estimator: it gives an estimate after a second of standstill", "[state_estimator]")
{
  estimation::StateEstimator estimator{ estimator_params() };

  drive_estimator(estimator, at_rest(), 1.0);
  const bool early = estimator.estimate().has_value();
  estimator.reset();
  drive_estimator(estimator, at_rest(), 2.0);

  CHECK_FALSE(early);
  REQUIRE(estimator.estimate());
  CHECK(estimator.stands_still());
}

TEST_CASE("State estimator: it does not start on a vehicle that moves", "[state_estimator]")
{
  estimation::StateEstimator estimator{ estimator_params() };

  drive_estimator(estimator, winding(), 5.0);

  CHECK_FALSE(estimator.estimate());
}

TEST_CASE("State estimator: it does not start without a fix", "[state_estimator]")
{
  estimation::StateEstimator estimator{ estimator_params() };

  drive_estimator(estimator, at_rest(), 3.0, { .fixes = false });

  CHECK_FALSE(estimator.estimate());
}

TEST_CASE("State estimator: it does not start without a compass reading", "[state_estimator]")
{
  estimation::StateEstimator estimator{ estimator_params() };

  drive_estimator(estimator, at_rest(), 3.0, { .compass = false });

  CHECK_FALSE(estimator.estimate());
}

TEST_CASE("State estimator: a constant speed on a straight is no standstill", "[state_estimator]")
{
  estimation::StateEstimator estimator{ estimator_params() };

  drive_estimator(estimator, cruising(), 3.0);

  CHECK_FALSE(estimator.stands_still());
}

TEST_CASE("State estimator: turning wheels are no standstill", "[state_estimator]")
{
  estimation::StateEstimator estimator{ estimator_params() };

  drive_estimator(estimator, at_rest(), 3.0, { .wheel_speed = 0.5 });

  CHECK_FALSE(estimator.stands_still());
}

TEST_CASE("State estimator: a slow crawl on a command to drive is no standstill", "[state_estimator]")
{
  // 0.1 m/s, straight, constant: the IMU reads as at rest, the fix is within its noise and the wheels cannot be read.
  auto drive = at_rest();
  drive.speed = [](double time) { return 0.1 * std::clamp(time - leave_time, 0.0, 1.0); };
  estimation::StateEstimator estimator{ estimator_params() };

  drive_estimator(estimator, drive, 8.0, { .held_until = leave_time });

  CHECK_FALSE(estimator.stands_still());
  REQUIRE(estimator.estimate());
  CHECK(estimator.estimate()->state.speed == Approx(0.1).margin(0.03));
}

TEST_CASE("State estimator: a held vehicle that creeps down a slope is no standstill", "[state_estimator]")
{
  // The brakes just carry the slope: 0.15 m/s, constant. One fix has a noise of 0.05 m/s for each axis, so it does not
  // show that speed for certain. The wheels cannot be read.
  auto drive = at_rest();
  drive.speed = [](double time) { return 0.15 * std::clamp(time - leave_time, 0.0, 1.0); };
  estimation::StateEstimator estimator{ estimator_params() };

  drive_estimator(estimator, drive, 8.0, { .fix_velocity_deviation = 0.05 });

  CHECK_FALSE(estimator.stands_still());
  REQUIRE(estimator.estimate());
  CHECK(estimator.estimate()->state.speed == Approx(0.15).margin(0.05));
}

TEST_CASE("State estimator: a held vehicle that stops stands still within two seconds", "[state_estimator]")
{
  auto drive = at_rest();
  drive.speed = [](double time) { return std::clamp(std::min(time - leave_time, 10.0 - time), 0.0, 2.0); };
  estimation::StateEstimator estimator{ estimator_params() };

  drive_estimator(estimator, drive, 12.0, { .wheels_roll = true, .fix_velocity_deviation = 0.05 });

  CHECK(estimator.stands_still());
}

TEST_CASE("State estimator: a vehicle that stops after its last fix stands still, and its position stays as certain",
  "[state_estimator]")
{
  // It drives at 2 m/s when the fixes end at 5 s, and stops at 10 s.
  auto drive = at_rest();
  drive.speed = [](double time) { return std::clamp(std::min(time - leave_time, 10.0 - time), 0.0, 2.0); };
  const Sources sources{ .wheels_roll = true, .last_fix = 5.0 };
  estimation::StateEstimator estimator{ estimator_params() };

  drive_estimator(estimator, drive, 12.0, sources);
  const bool stands = estimator.stands_still();
  const double soon = estimator.estimate()->position_standard_deviation();
  estimator.reset();
  drive_estimator(estimator, drive, 60.0, sources);

  CHECK(stands);
  CHECK(estimator.estimate()->position_standard_deviation() < soon + 0.05);
}

TEST_CASE("State estimator: without fixes, a held vehicle that still rolls slowly does not stand still yet",
  "[state_estimator]")
{
  // It brakes steadily, so the IMU reads a constant force. The wheels read nothing below 0.3 m/s, at 7.4 s.
  auto drive = at_rest();
  drive.speed = [](double time) { return std::clamp(std::min(time - leave_time, 0.5 * (8.0 - time)), 0.0, 2.0); };
  const Sources sources{ .wheels_roll = true, .last_fix = 5.0, .least_wheel_speed = 0.3 };
  estimation::StateEstimator estimator{ estimator_params() };

  drive_estimator(estimator, drive, 7.9, sources);
  const bool stands_early = estimator.stands_still();
  estimator.reset();
  drive_estimator(estimator, drive, 10.0, sources);

  CHECK_FALSE(stands_early);
  CHECK(estimator.stands_still());
}

TEST_CASE("State estimator: without fixes, a constant speed that the estimate shows is no standstill",
  "[state_estimator]")
{
  // The command holds the vehicle and no wheel speed comes: it slides on at 2 m/s.
  auto drive = at_rest();
  drive.speed = [](double time) { return std::clamp(time - leave_time, 0.0, 2.0); };
  estimation::StateEstimator estimator{ estimator_params() };

  drive_estimator(estimator, drive, 9.0, { .last_fix = 6.0 });

  CHECK_FALSE(estimator.stands_still());
}

TEST_CASE("State estimator: it does not start on a vehicle with a command to drive", "[state_estimator]")
{
  estimation::StateEstimator estimator{ estimator_params() };

  drive_estimator(estimator, at_rest(), 3.0, { .held_until = 0.0 });

  CHECK_FALSE(estimator.estimate());
}

TEST_CASE("State estimator: it follows a drive with late fixes from another clock", "[state_estimator]")
{
  constexpr double duration{ 20.0 };
  estimation::StateEstimator estimator{ estimator_params() };
  const auto drive = leaving();

  drive_estimator(estimator, drive, duration);

  const auto estimate = estimator.estimate();
  REQUIRE(estimate);
  const auto truth = moments_of(drive, duration).back();
  CHECK(estimate->valid_at == Approx(duration).margin(1e-6));
  CHECK(estimate->state.x == Approx(truth.position.x()).margin(0.03));
  CHECK(estimate->state.y == Approx(truth.position.y()).margin(0.03));
  CHECK(estimate->state.yaw == Approx(drive.yaw(duration)).margin(0.01));
  CHECK(estimate->state.speed == Approx(4.0).margin(0.02));
  CHECK(estimate->status.heading == control::EstimateStatus::aligned);
  CHECK_FALSE(estimator.stands_still());
}

TEST_CASE("State estimator: in a slide it is less certain of the heading", "[state_estimator]")
{
  auto drive = leaving();
  drive.yaw = [](double) { return 0.7; };
  estimation::StateEstimator rolls{ estimator_params() };
  estimation::StateEstimator slides{ estimator_params() };

  drive_estimator(rolls, drive, 20.0);
  drive_estimator(slides, drive, 20.0, { .slides_until = 20.0 });

  REQUIRE(rolls.estimate());
  REQUIRE(slides.estimate());
  CHECK(slides.estimate()->pose_covariance(2, 2) > 1.5 * rolls.estimate()->pose_covariance(2, 2));
}

TEST_CASE("State estimator: without fixes the wheels aid the speed", "[state_estimator][wheels]")
{
  estimation::StateEstimator estimator{ estimator_params() };

  drive_estimator(estimator, leaving(), 20.0, { .wheels_roll = true, .last_fix = 15.0 });

  REQUIRE(estimator.estimate());
  CHECK(estimator.estimate()->wheels_aid);
}

TEST_CASE("State estimator: in a slide the wheels do not aid the speed", "[state_estimator][wheels]")
{
  estimation::StateEstimator estimator{ estimator_params() };

  drive_estimator(estimator, leaving(), 20.0, { .wheels_roll = true, .last_fix = 15.0, .slides_until = 20.0 });

  REQUIRE(estimator.estimate());
  CHECK_FALSE(estimator.estimate()->wheels_aid);
}

TEST_CASE("State estimator: the wheels aid the speed again some time after a slide", "[state_estimator][wheels]")
{
  constexpr double slides_until{ 20.0 };
  const auto wait = estimator_params().wheels.wait_after_slide;
  const Sources sources{ .wheels_roll = true, .last_fix = 15.0, .slides_until = slides_until };
  estimation::StateEstimator soon{ estimator_params() };
  estimation::StateEstimator later{ estimator_params() };

  drive_estimator(soon, leaving(), slides_until + 0.9 * wait, sources);
  drive_estimator(later, leaving(), slides_until + 1.1 * wait, sources);

  REQUIRE(soon.estimate());
  REQUIRE(later.estimate());
  CHECK_FALSE(soon.estimate()->wheels_aid);
  CHECK(later.estimate()->wheels_aid);
}

TEST_CASE("State estimator: it gives the acceleration of base_link and the pull of the slope", "[state_estimator]")
{
  // 0.8 m/s² uphill, with the nose 0.05 rad up.
  auto drive = leaving();
  drive.yaw = [](double) { return 0.7; };
  estimation::StateEstimator estimator{ estimator_params() };

  drive_estimator(estimator, drive, 7.0);

  REQUIRE(estimator.imu());
  const auto& imu = *estimator.imu();
  CHECK(imu.measured_at == Approx(7.0).margin(1e-6));
  CHECK(imu.longitudinal_acceleration == Approx(0.8).margin(0.03));
  CHECK(imu.lateral_acceleration == Approx(0.0).margin(0.03));
  CHECK(imu.longitudinal_gravity == Approx(-control::standard_gravity * std::sin(0.05)).margin(0.03));
  CHECK(imu.normal_gravity == Approx(control::standard_gravity * std::cos(0.05)).margin(0.01));
  CHECK(imu.yaw_rate == Approx(0.0).margin(0.001));
  CHECK(imu.deviations.lateral_acceleration >= params().acceleration.white);
}

TEST_CASE("State estimator: it gives the slope of the ground and its trend", "[state_estimator][slope]")
{
  // Up a slope of 0.05 rad that eases by 0.01 rad per meter after 15 s, on a stiff suspension.
  constexpr double duration{ 15.5 };
  auto drive = leaving();
  drive.yaw = [](double) { return 0.7; };
  drive.pitch = [](double time) { return 0.05 - 0.04 * std::max(0.0, time - 15.0); };
  auto stiff = estimator_params();
  stiff.slope.suspension = { .pitch_gradient = 0.0, .roll_gradient = 0.0 };
  estimation::StateEstimator estimator{ stiff };

  drive_estimator(estimator, drive, duration);

  const auto estimate = estimator.estimate();
  REQUIRE(estimate);
  REQUIRE(estimate->slope);
  CHECK(estimate->slope->along(0.7) == Approx(std::tan(drive.pitch(duration))).margin(0.005));
  CHECK(estimate->slope->across(0.7) == Approx(0.0).margin(0.005));
  CHECK(estimate->slope->deviation_along(0.7) > 0.0);
  REQUIRE(estimate->slope_trend);
  CHECK(estimate->slope_trend->change_per_meter == Approx(-0.01).margin(0.002));
}

TEST_CASE("State estimator: the parameters come from the sensors of the vehicle", "[state_estimator]")
{
  control::SensorSet sensors;
  sensors.imu.timing.latency = 0.004;
  sensors.gnss.timing.latency = 0.1;
  sensors.gnss.code_only.position = { .white = 0.2, .markov_deviation = 1.2, .markov_time = 300.0 };
  sensors.compass.drive_coupling = 0.1;
  const Eigen::Isometry3d antenna{ Eigen::Translation3d{ 0.0, 0.0, 1.0 } };

  const auto from_sensors = estimation::state_estimator_params(
    sensors, Eigen::Isometry3d::Identity(), antenna, { .pitch_gradient = 0.01 }, { .side = 0.2 });

  CHECK(from_sensors.imu_clock.least_latency == 0.004);
  CHECK(from_sensors.gnss_clock.least_latency == 0.1);
  CHECK(from_sensors.filter.code_only.deviation == 1.2);
  CHECK(from_sensors.filter.code_only.time == 300.0);
  CHECK(from_sensors.filter.antenna.z() == 1.0);
  CHECK(from_sensors.compass.drive_coupling == 0.1);
  CHECK(from_sensors.slope.suspension.pitch_gradient == 0.01);
  CHECK(from_sensors.rolling.slip_per_force == 0.2);
}
