#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>

#include "control/angles.hpp"
#include "estimation/start_at_rest.hpp"
#include "synthetic_drive.hpp"

using Catch::Approx;

namespace {

using namespace synthetic;

constexpr double standstill_time{ 5.0 };

// A vehicle that stands on a slope and then drives off with bends.
auto standing_then_driving() -> Drive
{
  const auto driving = [](double time) { return std::max(0.0, time - standstill_time); };
  return { .yaw = [=](double time) { return 0.7 + 0.6 * (1.0 - std::cos(0.4 * driving(time))); },
    .pitch = [](double) { return 0.05; },
    .speed = [=](double time) { return std::min(4.0, 0.8 * driving(time)); } };
}


auto compass_at(const Drive& drive, double time) -> estimation::CompassReading
{
  return { .yaw = drive.yaw(time), .deviation = params().compass.white, .stamp = time };
}

}// namespace

TEST_CASE("Start at rest: the accelerometer gives the tilt, the compass the heading and the fix the position",
  "[start_at_rest]")
{
  const auto drive = standing_then_driving();
  const auto moments = moments_of(drive, 1.0);
  const Mounts mounts;

  const auto start = estimation::start_at_rest(params(),
    imu_reading(drive, moments[50], mounts).specific_force,
    fix_of(moments[50], drive, mounts),
    compass_at(drive, moments[50].time));

  CHECK(start.time == Approx(0.5));
  CHECK((start.attitude - moments[50].attitude).norm() < 1e-6);
  CHECK((start.position - moments[50].position).norm() < 1e-6);
  CHECK(start.velocity.norm() == 0.0);
}

TEST_CASE("Start at rest: the covariance states the true size of the errors, at rest and on the drive",
  "[start_at_rest][nees]")
{
  constexpr int runs{ 100 };
  constexpr std::size_t start_index{ 100 };
  constexpr std::size_t end_of_rest{ 490 };
  const auto drive = standing_then_driving();
  const auto moments = moments_of(drive, 25.0);
  const Mounts mounts;
  double at_rest_error = 0.0;
  double driving_error = 0.0;
  const auto normalized_error = [&](const estimation::NavigationFilter& filter, const Moment& truth) {
    const auto estimate = filter.estimate();
    const Eigen::Vector3d error{ estimate.state.x - truth.position.x(),
      estimate.state.y - truth.position.y(),
      control::wrap_angle(estimate.state.yaw - drive.yaw(truth.time)) };
    return error.dot(estimate.pose_covariance.ldlt().solve(error));
  };

  for (int run = 0; run < runs; ++run) {
    RandomErrors errors{ static_cast<unsigned>(500 + run) };
    Eigen::Vector3d force_sum = Eigen::Vector3d::Zero();
    for (std::size_t index = 1; index <= start_index; ++index) {
      auto reading = imu_reading(drive, moments[index], mounts);
      errors.add_to(reading);
      force_sum += reading.specific_force;
    }
    auto fix = fix_of(moments[start_index], drive, mounts);
    errors.add_to(fix);
    auto compass = compass_at(drive, moments[start_index].time);
    errors.add_to(compass);
    estimation::NavigationFilter filter{ params(),
      estimation::start_at_rest(params(), force_sum / static_cast<double>(start_index), fix, compass) };
    filter.correct(fix);
    filter.correct(compass);

    for (std::size_t index = start_index + 1; index < moments.size(); ++index) {
      auto reading = imu_reading(drive, moments[index], mounts);
      errors.add_to(reading);
      filter.predict(reading);
      if (index <= end_of_rest) {
        filter.correct(estimation::Standstill{ .velocity_deviation = 0.01, .turn_rate_deviation = 0.0005 });
      } else {
        filter.correct(estimation::RollingStraight{ .lateral_deviation = 0.05 });
      }
      if (index % readings_per_fix == 0) {
        auto next_fix = fix_of(moments[index], drive, mounts);
        errors.add_to(next_fix);
        filter.correct(next_fix);
      }
      if (index == end_of_rest) { at_rest_error += normalized_error(filter, moments[index]) / runs; }
    }
    driving_error += normalized_error(filter, moments.back()) / runs;
  }

  CHECK(at_rest_error == Approx(3.0).margin(chi_squared_band(3, runs)));
  CHECK(driving_error == Approx(3.0).margin(chi_squared_band(3, runs)));
}
