#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <functional>
#include <random>
#include <vector>

#include "control/angles.hpp"
#include "control/vehicle_state.hpp"
#include "estimation/navigation_filter.hpp"
#include "synthetic_drive.hpp"

using Catch::Approx;

namespace {

using namespace synthetic;

using ImuErrors = std::function<void(control::RawImuReading&)>;
using FixErrors = std::function<void(control::GnssReading&)>;
using Corrections = std::function<void(estimation::NavigationFilter&)>;

// Runs the filter over a drive from `start`, with the readings changed by the error functions. `corrections` comes
// after each IMU reading.
auto run(const Drive& drive,
  const std::vector<Moment>& moments,
  const estimation::NavigationStart& start,
  const ImuErrors& imu_errors = [](control::RawImuReading&) {},
  const FixErrors& fix_errors = [](control::GnssReading&) {},
  const Corrections& corrections = [](estimation::NavigationFilter&) {},
  const estimation::NavigationFilterParams& model = params()) -> estimation::NavigationFilter
{
  const Mounts mounts;
  estimation::NavigationFilter filter{ model, start };
  for (std::size_t index = 1; index < moments.size(); ++index) {
    auto reading = imu_reading(drive, moments[index], mounts);
    imu_errors(reading);
    filter.predict(reading);
    corrections(filter);
    if (index % readings_per_fix == 0) {
      auto fix = fix_of(moments[index], drive, mounts);
      fix_errors(fix);
      filter.correct(fix);
    }
  }
  return filter;
}

auto yaw_of(const Eigen::Matrix3d& attitude) -> double { return std::atan2(attitude(1, 0), attitude(0, 0)); }

}// namespace

TEST_CASE("Navigation filter: with exact readings it follows a drive over hills at the origin of base_link",
  "[navigation_filter]")
{
  const auto drive = winding();
  const auto moments = moments_of(drive, 30.0);

  const auto estimate = run(drive, moments, start_of(moments.front())).estimate();

  const auto& truth = moments.back();
  CHECK(estimate.valid_at == Approx(30.0));
  CHECK(estimate.state.x == Approx(truth.position.x()).margin(0.002));
  CHECK(estimate.state.y == Approx(truth.position.y()).margin(0.002));
  CHECK(control::wrap_angle(estimate.state.yaw - yaw_of(truth.attitude)) == Approx(0.0).margin(0.001));
  CHECK(estimate.state.speed == Approx(truth.velocity.norm()).margin(0.005));
  CHECK(estimate.position_source == control::PositionSource::rtk_fixed);
}

TEST_CASE("Navigation filter: with no fix the IMU carries the state, and the position becomes less certain",
  "[navigation_filter]")
{
  const auto drive = winding();
  const auto moments = moments_of(drive, 5.0);
  const Mounts mounts;
  estimation::NavigationFilter filter{ params(mounts), start_of(moments.front()) };
  const double at_start = filter.estimate().position_standard_deviation();

  for (std::size_t index = 1; index < moments.size(); ++index) {
    filter.predict(imu_reading(drive, moments[index], mounts));
  }

  const auto estimate = filter.estimate();
  CHECK(estimate.state.x == Approx(moments.back().position.x()).margin(0.01));
  CHECK(estimate.state.y == Approx(moments.back().position.y()).margin(0.01));
  CHECK(estimate.position_standard_deviation() > 5.0 * at_start);
}

TEST_CASE("Navigation filter: a reading that is not newer than the state changes nothing", "[navigation_filter]")
{
  const auto drive = winding();
  const auto moments = moments_of(drive, 1.0);
  auto filter = run(drive, moments, start_of(moments.front()));
  const auto before = filter.state();
  const auto covariance = filter.covariance();

  filter.predict(imu_reading(drive, moments[50], Mounts{}));

  CHECK(filter.state().time == before.time);
  CHECK(filter.state().position == before.position);
  CHECK(filter.covariance() == covariance);
}

TEST_CASE("Navigation filter: it finds a wrong start heading in the first ten meters", "[navigation_filter]")
{
  const Drive straight{ .yaw = [](double) { return 0.4; },
    .pitch = [](double) { return 0.0; },
    .speed = [](double t) { return std::min(2.0, 0.8 * t); } };
  const auto moments = moments_of(straight, 6.25);
  auto start = start_of(moments.front());
  start.attitude = Eigen::AngleAxisd{ 15.0 * degree, Eigen::Vector3d::UnitZ() } * start.attitude;
  start.yaw_deviation = 15.0 * degree;

  const auto estimate = run(straight, moments, start).estimate();

  REQUIRE(moments.back().position.norm() == Approx(10.0).margin(0.1));
  CHECK(std::abs(control::wrap_angle(estimate.state.yaw - 0.4)) < 2.0 * degree);
}

TEST_CASE("Navigation filter: it finds the bias of the gyro and of the accelerometer while the vehicle turns and tilts",
  "[navigation_filter]")
{
  const auto drive = winding();
  const auto moments = moments_of(drive, 60.0);
  const Eigen::Vector3d gyro_bias{ 0.004, -0.003, 0.006 };
  const Eigen::Vector3d accelerometer_bias{ 0.04, 0.05, -0.03 };
  const Eigen::Matrix3d to_unit = Mounts{}.imu.linear().transpose();

  const auto filter = run(drive, moments, start_of(moments.front()), [&](control::RawImuReading& reading) {
    reading.angular_rate += to_unit * gyro_bias;
    reading.specific_force += to_unit * accelerometer_bias;
  });

  CHECK((filter.state().gyro_bias - gyro_bias).norm() < 0.0005);
  CHECK((filter.state().accelerometer_bias - accelerometer_bias).norm() < 0.015);
}

TEST_CASE("Navigation filter: at rest no exact reading shows the heading, so it becomes less certain with the gyro bias",
  "[navigation_filter]")
{
  const auto drive = at_rest();
  const auto moments = moments_of(drive, 60.0);
  const auto start = start_of(moments.front());

  const auto estimate = run(drive, moments, start).estimate();

  const double expected = std::hypot(start.yaw_deviation, params().angular_rate.bias * 60.0);
  CHECK(std::sqrt(estimate.pose_covariance(2, 2)) == Approx(expected).epsilon(0.02));
}

TEST_CASE("Navigation filter: many fixes do not make the position more certain than their correlated error",
  "[navigation_filter]")
{
  const auto drive = winding();
  const auto moments = moments_of(drive, 60.0);

  const auto estimate = run(drive, moments, start_of(moments.front())).estimate();

  CHECK(estimate.position_standard_deviation() > 0.008);
  CHECK(estimate.position_standard_deviation() < 0.02);
}

TEST_CASE("Navigation filter: when the fix gets worse the position slowly becomes less certain and does not step",
  "[navigation_filter]")
{
  const auto drive = winding();
  const auto moments = moments_of(drive, 60.0);
  auto filter = run(drive, moments, start_of(moments.front()));
  auto fix = fix_of(moments.back(), drive, Mounts{});
  fix.fix = control::GnssFix::rtk_float;
  fix.position_deviation = 0.2;
  fix.x += 0.3;

  filter.correct(fix);

  const auto estimate = filter.estimate();
  CHECK(estimate.state.x == Approx(moments.back().position.x()).margin(0.01));
  CHECK(estimate.position_standard_deviation() < 0.02);
  CHECK(estimate.position_source == control::PositionSource::rtk_float);
}

TEST_CASE("Navigation filter: when the fix gets better the position moves to it", "[navigation_filter]")
{
  const auto drive = at_rest();
  const auto moments = moments_of(drive, 10.0);
  auto start = start_of(moments.front());
  start.position.x() = 0.5;
  start.position_deviation = 0.7;
  auto filter = run(drive, moments, start, [](control::RawImuReading&) {}, [](control::GnssReading& fix) {
    fix.fix = control::GnssFix::code_only;
    fix.position_deviation = 0.7;
    fix.x += 0.5;
  });
  REQUIRE(filter.estimate().state.x == Approx(0.5).margin(0.05));

  filter.correct(fix_of(moments.back(), drive, Mounts{}));

  CHECK(filter.estimate().state.x == Approx(0.0).margin(0.01));
}

TEST_CASE("Navigation filter: a source with no vertical part corrects the horizontal state", "[navigation_filter]")
{
  const auto drive = winding();
  const auto moments = moments_of(drive, 30.0);

  const auto estimate = run(drive, moments, start_of(moments.front()), [](control::RawImuReading&) {}, [](control::GnssReading& fix) {
    fix.vertical.reset();
  }).estimate();

  CHECK(estimate.state.x == Approx(moments.back().position.x()).margin(0.005));
  CHECK(estimate.state.y == Approx(moments.back().position.y()).margin(0.005));
}

namespace {

struct MeanSquaredErrors
{
  double pose{};// normalized, over x, y and yaw: 3 on average for a true covariance
  double speed{};// normalized: 1 on average
};

auto mean_normalized_errors(const Drive& drive,
  double duration,
  int runs,
  const Corrections& corrections = [](estimation::NavigationFilter&) {},
  const estimation::NavigationFilterParams& model = params()) -> MeanSquaredErrors
{
  const auto moments = moments_of(drive, duration);
  const auto& truth = moments.back();
  MeanSquaredErrors mean;
  for (int index = 0; index < runs; ++index) {
    RandomErrors errors{ static_cast<unsigned>(100 + index), model };
    auto start = start_of(moments.front());
    start.position += start.position_deviation * errors.draw();
    start.velocity += start.velocity_deviation * errors.draw();
    const Eigen::Vector3d turn = errors.draw().cwiseProduct(Eigen::Vector3d{ 0.01, 0.01, 0.05 });
    start.attitude = Eigen::AngleAxisd{ turn.norm(), turn.normalized() } * start.attitude;
    const auto estimate = run(
      drive,
      moments,
      start,
      [&](control::RawImuReading& reading) { errors.add_to(reading); },
      [&](control::GnssReading& fix) { errors.add_to(fix); },
      corrections,
      model)
                            .estimate();
    const Eigen::Vector3d pose_error{ estimate.state.x - truth.position.x(),
      estimate.state.y - truth.position.y(),
      control::wrap_angle(estimate.state.yaw - yaw_of(truth.attitude)) };
    const double speed_error = estimate.state.speed - truth.velocity.dot(truth.attitude.col(0));
    mean.pose += pose_error.dot(estimate.pose_covariance.ldlt().solve(pose_error)) / runs;
    mean.speed += speed_error * speed_error / estimate.speed_variance / runs;
  }
  return mean;
}

}// namespace

TEST_CASE("Navigation filter: the covariance states the true size of the errors on a drive over hills",
  "[navigation_filter][nees]")
{
  constexpr int runs{ 100 };

  const auto mean = mean_normalized_errors(winding(), 20.0, runs);

  CHECK(mean.pose == Approx(3.0).margin(chi_squared_band(3, runs)));
  CHECK(mean.speed == Approx(1.0).margin(chi_squared_band(1, runs)));
}

namespace {

void stand_still(estimation::NavigationFilter& filter)
{
  filter.correct(estimation::Standstill{ .velocity_deviation = 0.01, .turn_rate_deviation = 0.0005 });
}

void roll_straight(estimation::NavigationFilter& filter)
{
  filter.correct(estimation::RollingStraight{ .lateral_deviation = 0.05 });
}

auto yaw_deviation_of(const control::StateEstimate& estimate) -> double
{
  return std::sqrt(estimate.pose_covariance(2, 2));
}

}// namespace

TEST_CASE("Navigation filter: a standstill shows the bias of the gyro and holds the heading", "[navigation_filter]")
{
  const auto drive = at_rest();
  const auto moments = moments_of(drive, 60.0);
  const auto start = start_of(moments.front());

  const auto filter = run(
    drive,
    moments,
    start,
    [](control::RawImuReading& reading) { reading.angular_rate.z() += 0.005; },
    [](control::GnssReading&) {},
    stand_still);

  CHECK(filter.state().gyro_bias.z() == Approx(0.005).margin(0.0001));
  CHECK(filter.estimate().state.yaw == Approx(0.0).margin(0.002));
  CHECK(yaw_deviation_of(filter.estimate()) < 1.1 * start.yaw_deviation);
}

TEST_CASE("Navigation filter: tires that roll straight show the heading on a straight at constant speed",
  "[navigation_filter]")
{
  const auto drive = cruising();
  const auto moments = moments_of(drive, 10.0);
  auto start = start_of(moments.front());
  start.attitude = Eigen::AngleAxisd{ 0.1, Eigen::Vector3d::UnitZ() } * start.attitude;
  start.yaw_deviation = 0.1;

  const auto estimate =
    run(drive, moments, start, [](control::RawImuReading&) {}, [](control::GnssReading&) {}, roll_straight).estimate();

  CHECK(estimate.state.yaw == Approx(0.4).margin(0.005));
  CHECK(yaw_deviation_of(estimate) < 0.01);
}

TEST_CASE("Navigation filter: with standstill readings the covariance states the true size of the errors at rest",
  "[navigation_filter][nees]")
{
  constexpr int runs{ 40 };

  const auto mean = mean_normalized_errors(at_rest(), 60.0, runs, stand_still);

  CHECK(mean.pose == Approx(3.0).margin(chi_squared_band(3, runs)));
}

TEST_CASE("Navigation filter: with rolling tires the covariance states the true size of the errors on a straight",
  "[navigation_filter][nees]")
{
  constexpr int runs{ 40 };

  const auto mean = mean_normalized_errors(cruising(), 60.0, runs, roll_straight);

  CHECK(mean.pose == Approx(3.0).margin(chi_squared_band(3, runs)));
  CHECK(mean.speed == Approx(1.0).margin(chi_squared_band(1, runs)));
}

TEST_CASE("Navigation filter: before the vehicle moves, the compass gives the heading within its bias",
  "[navigation_filter]")
{
  const auto drive = at_rest();
  const auto moments = moments_of(drive, 10.0);
  auto start = start_of(moments.front());
  start.yaw_deviation = 1.0;
  start.position_deviation = 10.0;

  const auto estimate = run(drive, moments, start, [](control::RawImuReading&) {}, [](control::GnssReading&) {},
    [](estimation::NavigationFilter& filter) {
      stand_still(filter);
      filter.correct(estimation::CompassReading{ .yaw = 0.3, .deviation = 0.005 });
    }).estimate();

  CHECK(estimate.state.yaw == Approx(0.3).margin(0.005));
  CHECK(yaw_deviation_of(estimate) == Approx(params().compass.bias).epsilon(0.1));
}

TEST_CASE("Navigation filter: a drive shows the bias of the compass", "[navigation_filter]")
{
  constexpr double compass_bias{ 0.06 };
  const auto drive = winding();
  const auto moments = moments_of(drive, 30.0);

  const auto filter = run(drive, moments, start_of(moments.front()), [](control::RawImuReading&) {},
    [](control::GnssReading&) {}, [&](estimation::NavigationFilter& at) {
      at.correct(estimation::CompassReading{
        .yaw = control::wrap_angle(drive.yaw(at.state().time) + compass_bias), .deviation = 0.005 });
    });

  CHECK(filter.state().compass_bias == Approx(compass_bias).margin(0.005));
  CHECK(filter.estimate().state.yaw == Approx(drive.yaw(30.0)).margin(0.005));
}

TEST_CASE("Navigation filter: a compass reading on the other side of the south is near the heading",
  "[navigation_filter]")
{
  auto drive = at_rest();
  drive.yaw = [](double) { return 3.13; };
  const auto moments = moments_of(drive, 1.0);

  const auto estimate = run(drive, moments, start_of(moments.front()), [](control::RawImuReading&) {},
    [](control::GnssReading&) {}, [](estimation::NavigationFilter& filter) {
      filter.correct(estimation::CompassReading{ .yaw = -3.13, .deviation = 0.005 });
    }).estimate();

  CHECK(std::abs(control::wrap_angle(estimate.state.yaw - 3.13)) < 0.03);
}

TEST_CASE("Navigation filter: the heading is initializing until the drive shows it", "[navigation_filter]")
{
  const auto drive = cruising();
  const auto moments = moments_of(drive, 10.0);
  auto start = start_of(moments.front());
  start.yaw_deviation = 0.3;

  const auto at_start = estimation::NavigationFilter{ params(), start }.estimate();
  const auto later =
    run(drive, moments, start, [](control::RawImuReading&) {}, [](control::GnssReading&) {}, roll_straight).estimate();

  CHECK(at_start.status.heading == control::EstimateStatus::initializing);
  CHECK(later.status.heading == control::EstimateStatus::aligned);
}

TEST_CASE("Navigation filter: the covariance is large enough for an IMU with scale factor errors",
  "[navigation_filter][nees]")
{
  constexpr int runs{ 100 };
  auto model = params();
  model.acceleration.scale = 0.01;
  model.angular_rate.scale = 0.01;

  const auto mean = mean_normalized_errors(winding(), 20.0, runs, roll_straight, model);

  // The filter has no state for the scale factors. It must not state too small an error.
  CHECK(mean.pose < 3.0 + chi_squared_band(3, runs));
  CHECK(mean.speed < 1.0 + chi_squared_band(1, runs));
}

TEST_CASE("Navigation filter: without fixes the heading of a vehicle that turns one way is as uncertain as its error",
  "[navigation_filter][nees]")
{
  // The scale factor error of the gyro then adds up over the turns. The fixes end after 10 s.
  constexpr int runs{ 100 };
  constexpr double last_fix{ 10.0 };
  auto drive = cruising();
  drive.yaw = [](double time) { return 0.4 * time; };
  auto model = params();
  model.angular_rate = { .white = 0.002, .bias = 0.001, .scale = 0.01 };
  const Mounts mounts;
  const auto moments = moments_of(drive, 60.0);

  double mean = 0.0;
  for (int index = 0; index < runs; ++index) {
    RandomErrors errors{ static_cast<unsigned>(300 + index), model };
    estimation::NavigationFilter filter{ model, start_of(moments.front()) };
    for (std::size_t step = 1; step < moments.size(); ++step) {
      auto reading = imu_reading(drive, moments[step], mounts);
      errors.add_to(reading);
      filter.predict(reading);
      if (moments[step].time <= last_fix and step % readings_per_fix == 0) {
        auto fix = fix_of(moments[step], drive, mounts);
        errors.add_to(fix);
        filter.correct(fix);
      }
    }
    const auto estimate = filter.estimate();
    const double error = control::wrap_angle(estimate.state.yaw - yaw_of(moments.back().attitude));
    mean += error * error / estimate.pose_covariance(2, 2) / runs;
  }

  CHECK(mean < 1.0 + chi_squared_band(1, runs));
}

namespace {

struct WheelRun
{
  double scale{};// the wheels read this fraction too much
  double spin{};// [m/s] the wheels turn faster than the ground from the last fix on
  double last_fix{ 1e9 };// [s]
  bool wheels{ true };
  estimation::NavigationFilterTuning tuning{};
};

// Drives with a bias of the accelerometer, which the filter does not know when the fixes end.
auto run_with_wheels(const Drive& drive, double duration, const WheelRun& settings) -> estimation::NavigationFilter
{
  const Mounts mounts;
  const auto moments = moments_of(drive, duration);
  auto model = params(mounts);
  model.tuning = settings.tuning;
  estimation::NavigationFilter filter{ model, start_of(moments.front()) };
  for (std::size_t index = 1; index < moments.size(); ++index) {
    const auto& moment = moments[index];
    const bool fixes = moment.time <= settings.last_fix;
    auto reading = imu_reading(drive, moment, mounts);
    if (not fixes) { reading.specific_force.x() += 0.02; }
    filter.predict(reading);
    if (index % readings_per_fix != 0) { continue; }
    if (fixes) { filter.correct(fix_of(moment, drive, mounts)); }
    if (settings.wheels) {
      const double spin = fixes ? 0.0 : settings.spin;
      filter.correct(estimation::WheelSpeed{ .speed = (1.0 + settings.scale) * drive.speed(moment.time) + spin,
        .deviation = 0.02,
        .stamp = moment.time });
    }
  }
  return filter;
}

}// namespace

TEST_CASE("Navigation filter: fixes show the scale of the wheel speed", "[navigation_filter][wheels]")
{
  const auto filter = run_with_wheels(winding(), 120.0, { .scale = 0.03 });

  CHECK(filter.state().wheel_scale == Approx(0.03).margin(0.003));
  const auto learned = filter.estimate().wheel_scale;
  REQUIRE(learned.has_value());
  CHECK(learned->error == filter.state().wheel_scale);
  CHECK(std::abs(learned->error - 0.03) < 3.0 * learned->deviation);
  CHECK(learned->deviation < 0.01);
}

TEST_CASE("Navigation filter: while fixes come the wheel speed does not move the estimate",
  "[navigation_filter][wheels]")
{
  const auto with = run_with_wheels(winding(), 20.0, { .scale = 0.03 }).estimate();
  const auto without = run_with_wheels(winding(), 20.0, { .wheels = false }).estimate();

  CHECK(with.state.x == Approx(without.state.x).margin(1e-9));
  CHECK(with.state.speed == Approx(without.state.speed).margin(1e-9));
  CHECK(with.speed_variance == Approx(without.speed_variance));
  CHECK_FALSE(with.wheels_aid);
}

TEST_CASE("Navigation filter: without fixes the wheel speed less its scale holds the speed",
  "[navigation_filter][wheels]")
{
  const double truth = winding().speed(50.0);
  const auto with = run_with_wheels(winding(), 50.0, { .scale = 0.03, .last_fix = 20.0 }).estimate();
  const auto without = run_with_wheels(winding(), 50.0, { .last_fix = 20.0, .wheels = false }).estimate();

  CHECK(std::abs(without.state.speed - truth) > 0.1);
  CHECK(with.state.speed == Approx(truth).margin(0.05));
  CHECK(with.wheels_aid);
  CHECK_FALSE(without.wheels_aid);
}

TEST_CASE("Navigation filter: without fixes the position is dead reckoning, and the speed too without wheels",
  "[navigation_filter][wheels]")
{
  using control::EstimateStatus;
  const auto fixes = run_with_wheels(winding(), 20.0, {}).estimate();
  const auto wheels = run_with_wheels(winding(), 25.0, { .last_fix = 20.0 }).estimate();
  const auto nothing = run_with_wheels(winding(), 25.0, { .last_fix = 20.0, .wheels = false }).estimate();

  CHECK(fixes.status.position == EstimateStatus::aligned);
  CHECK(fixes.status.speed == EstimateStatus::aligned);
  CHECK(wheels.status.position == EstimateStatus::dead_reckoning);
  CHECK(wheels.status.speed == EstimateStatus::aligned);
  CHECK(nothing.status.speed == EstimateStatus::dead_reckoning);
}

TEST_CASE("Navigation filter: without fixes wheels that spin do not move the speed", "[navigation_filter][wheels]")
{
  const auto spinning = run_with_wheels(winding(), 30.0, { .spin = 1.0, .last_fix = 20.0 }).estimate();
  const auto without = run_with_wheels(winding(), 30.0, { .last_fix = 20.0, .wheels = false }).estimate();

  CHECK(spinning.state.speed == Approx(without.state.speed).margin(1e-9));
  CHECK_FALSE(spinning.wheels_aid);
}

TEST_CASE("Navigation filter: a wide gate lets a wheel speed far from the estimate correct it",
  "[navigation_filter][wheels]")
{
  const auto wide = run_with_wheels(
    winding(), 30.0, { .spin = 1.0, .last_fix = 20.0, .tuning = { .wheel_gate_deviations = 1000.0 } });

  CHECK(wide.estimate().wheels_aid);
}

TEST_CASE("Navigation filter: the noise of the fixes and of a maneuver is as its tuning states", "[navigation_filter]")
{
  const auto yaw_variance = [](const estimation::NavigationFilterTuning& tuning) {
    auto model = params();
    model.angular_rate.scale = 0.01;
    model.tuning = tuning;
    const auto drive = winding();
    const auto moments = moments_of(drive, 20.0);
    const auto none = [](auto&) {};
    return run(drive, moments, start_of(moments.front()), none, none, none, model).estimate().pose_covariance;
  };
  const auto usual = yaw_variance({});

  CHECK(yaw_variance({ .maneuver_time = 20.0 })(2, 2) > usual(2, 2));
  CHECK(yaw_variance({ .least_noise_fraction = 5.0 })(0, 0) > usual(0, 0));
}

namespace {

struct JumpingFixes
{
  double from{ 20.0 };// [s]
  double to{ 1e9 };// [s]
  Eigen::Vector2d offset{ 0.0, 1.0 };// [m]
  bool alternates{ false };// each fix jumps to the other side of the one before
  double outage_from{ 1e9 };// [s] no fix from here until the jump starts
};

auto run_with_jump(double duration, const JumpingFixes& jump) -> estimation::NavigationFilter
{
  const Mounts mounts;
  const auto drive = winding();
  const auto moments = moments_of(drive, duration);
  estimation::NavigationFilter filter{ params(mounts), start_of(moments.front()) };
  double side = 1.0;
  for (std::size_t index = 1; index < moments.size(); ++index) {
    const auto& moment = moments[index];
    filter.predict(imu_reading(drive, moment, mounts));
    if (index % readings_per_fix != 0) { continue; }
    if (moment.time >= jump.outage_from and moment.time < jump.from) { continue; }
    auto fix = fix_of(moment, drive, mounts);
    if (moment.time >= jump.from and moment.time < jump.to) {
      fix.x += side * jump.offset.x();
      fix.y += side * jump.offset.y();
      if (jump.alternates) { side = -side; }
    }
    filter.correct(fix);
  }
  return filter;
}

auto position_error(const estimation::NavigationFilter& filter, double time) -> Eigen::Vector2d
{
  const auto truth = moments_of(winding(), time).back();
  const auto state = filter.estimate().state;
  return { state.x - truth.position.x(), state.y - truth.position.y() };
}

}// namespace

TEST_CASE("Navigation filter: a short jump of the fixes moves nothing, and each fix counts as rejected",
  "[navigation_filter][gate]")
{
  const auto filter = run_with_jump(22.0, { .from = 20.0, .to = 22.0 });

  const auto estimate = filter.estimate();
  CHECK(position_error(filter, 22.0).norm() < 0.03);
  CHECK(estimate.rejected_fixes >= 15);
  CHECK(estimate.position_resets == 0);
}

TEST_CASE("Navigation filter: while the gate rejects the position of the fixes, their velocity still holds the speed",
  "[navigation_filter][gate]")
{
  const auto estimate = run_with_jump(22.0, { .from = 20.0 }).estimate();

  CHECK(estimate.status.position == control::EstimateStatus::dead_reckoning);
  CHECK(estimate.status.speed == control::EstimateStatus::aligned);
  CHECK(estimate.state.speed == Approx(winding().speed(22.0)).margin(0.02));
}

TEST_CASE("Navigation filter: fixes that agree on another position for some seconds correct it in one step",
  "[navigation_filter][gate]")
{
  const auto before = run_with_jump(22.8, { .from = 20.0 });
  const auto after = run_with_jump(23.5, { .from = 20.0 });

  CHECK(position_error(before, 22.8).norm() < 0.05);
  CHECK(position_error(after, 23.5).y() == Approx(1.0).margin(0.03));
  CHECK(after.estimate().position_resets == 1);
  CHECK(after.estimate().status.position == control::EstimateStatus::aligned);
}

TEST_CASE("Navigation filter: a correction of the position does not turn the vehicle or change its speed",
  "[navigation_filter][gate]")
{
  const auto corrected = run_with_jump(23.5, { .from = 20.0 }).estimate();
  const auto without = run_with_jump(23.5, { .from = 1e9 }).estimate();

  CHECK(corrected.state.yaw == Approx(without.state.yaw).margin(0.005));
  CHECK(corrected.state.speed == Approx(without.state.speed).margin(0.02));
}

TEST_CASE("Navigation filter: fixes that disagree with each other never correct the position",
  "[navigation_filter][gate]")
{
  const auto filter = run_with_jump(30.0, { .from = 20.0, .alternates = true });

  CHECK(position_error(filter, 30.0).norm() < 0.3);
  CHECK(filter.estimate().position_resets == 0);
}

TEST_CASE("Navigation filter: after an outage a few fixes that agree are enough to correct the position",
  "[navigation_filter][gate]")
{
  const auto filter = run_with_jump(20.5, { .from = 20.0, .offset = { 0.0, 5.0 }, .outage_from = 15.0 });

  CHECK(position_error(filter, 20.5).y() == Approx(5.0).margin(0.05));
}

TEST_CASE("Navigation filter: it reports how far a correction moved the position", "[navigation_filter][gate]")
{
  const auto corrected = run_with_jump(23.5, { .from = 20.0 }).estimate();
  const auto without = run_with_jump(23.5, { .from = 1e9 }).estimate();

  CHECK(corrected.odom_to_map.translation.x() == Approx(0.0).margin(0.05));
  CHECK(corrected.odom_to_map.translation.y() == Approx(1.0).margin(0.05));
  CHECK(without.odom_to_map.translation.isZero(0.0));
}
