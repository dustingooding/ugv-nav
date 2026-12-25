#include <algorithm>
#include <cmath>
#include <numbers>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "control/chassis.hpp"
#include "control/raw_imu.hpp"

using Catch::Approx;
using control::standard_gravity;

namespace {
auto settings_for(const Eigen::Isometry3d& mount) -> control::RawImuAdapterSettings
{
  return { .mount = mount,
    .deviations = { .acceleration = 0.03, .angular_rate = 0.002 },
    .yaw_acceleration_time_constant = 0.1,
    .tilt_time_constant = 3.0 };
}

// The specific force of a level unit at rest, with its x axis along base_link's.
auto level_at_rest() -> control::RawImuReading
{
  return { .specific_force = { 0.0, 0.0, standard_gravity }, .angular_rate = Eigen::Vector3d::Zero(), .stamp = 0.0 };
}
}// namespace

TEST_CASE("A raw IMU adapter gives no acceleration and full normal gravity for a level unit at rest", "[raw_imu]")
{
  control::RawImuAdapter adapter{ settings_for(Eigen::Isometry3d::Identity()) };

  auto sample = level_at_rest();
  sample.stamp = 2.5;
  const auto reading = adapter.update(sample, std::nullopt);

  CHECK(reading.longitudinal_acceleration == Approx(0.0).margin(1e-9));
  CHECK(reading.lateral_acceleration == Approx(0.0).margin(1e-9));
  CHECK(reading.longitudinal_gravity == Approx(0.0).margin(1e-9));
  CHECK(reading.lateral_gravity == Approx(0.0).margin(1e-9));
  CHECK(reading.normal_gravity == Approx(standard_gravity));
  CHECK(reading.measured_at == 2.5);
}

TEST_CASE("A raw IMU adapter gives the pull of a slope from the tilt", "[raw_imu]")
{
  // Nose down on a 0.1 rad slope: gravity pulls forward.
  control::RawImuAdapter adapter{ settings_for(Eigen::Isometry3d::Identity()) };
  constexpr double slope = 0.1;
  const control::RawImuReading sample{
    .specific_force = { -standard_gravity * std::sin(slope), 0.0, standard_gravity * std::cos(slope) },
    .angular_rate = Eigen::Vector3d::Zero(),
    .stamp = 0.0
  };

  const auto reading = adapter.update(sample, std::nullopt);

  CHECK(reading.longitudinal_gravity == Approx(standard_gravity * std::sin(slope)));
  CHECK(reading.normal_gravity == Approx(standard_gravity * std::cos(slope)));
  CHECK(reading.longitudinal_acceleration == Approx(0.0).margin(1e-9));
}

TEST_CASE("A raw IMU adapter turns the reading of a yawed mount into the axes of base_link", "[raw_imu]")
{
  // The unit's x axis points left: a forward acceleration reads on its −y axis.
  Eigen::Isometry3d mount = Eigen::Isometry3d::Identity();
  mount.linear() = Eigen::AngleAxisd(std::numbers::pi / 2.0, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  control::RawImuAdapter adapter{ settings_for(mount) };
  const control::PlanarMotion motion{ .longitudinal_acceleration = 1.5 };
  control::RawImuReading sample{ .specific_force = { 0.0, -1.5, standard_gravity },
    .angular_rate = { 0.0, 0.0, 0.2 },
    .stamp = 0.0 };
  adapter.update(sample, motion);

  sample.stamp = 0.01;
  const auto reading = adapter.update(sample, motion);

  CHECK(reading.longitudinal_acceleration == Approx(1.5));
  CHECK(reading.lateral_acceleration == Approx(0.0).margin(1e-9));
  CHECK(reading.yaw_rate == Approx(0.2));
}

TEST_CASE("A raw IMU adapter removes the turn over the lever arm of the mount", "[raw_imu]")
{
  // A unit 1 m ahead of base_link in a steady turn at 0.5 rad/s reads the centripetal acceleration of its point.
  const auto mount = control::pose_at(1.0, 0.0, 0.0);
  control::RawImuAdapter adapter{ settings_for(mount) };
  constexpr double yaw_rate = 0.5;
  const control::RawImuReading sample{ .specific_force = { -yaw_rate * yaw_rate, 0.0, standard_gravity },
    .angular_rate = { 0.0, 0.0, yaw_rate },
    .stamp = 0.0 };

  adapter.update(sample, control::PlanarMotion{});
  auto later = sample;
  later.stamp = 0.01;
  const auto reading = adapter.update(later, control::PlanarMotion{});

  CHECK(reading.longitudinal_acceleration == Approx(0.0).margin(1e-6));
  CHECK(reading.longitudinal_gravity == Approx(0.0).margin(1e-6));
}

TEST_CASE("A raw IMU adapter states the deviations of the unit in base_link", "[raw_imu]")
{
  control::RawImuAdapter adapter{ settings_for(Eigen::Isometry3d::Identity()) };
  adapter.update(level_at_rest(), std::nullopt);
  auto sample = level_at_rest();
  sample.stamp = 0.01;

  const auto reading = adapter.update(sample, std::nullopt);

  CHECK(reading.deviations.longitudinal_acceleration == Approx(0.03));
  CHECK(reading.deviations.yaw_rate == Approx(0.002));
  CHECK(reading.deviations.yaw_acceleration > 0.0);
}

TEST_CASE("A raw IMU adapter removes the sway of the body on its suspension", "[raw_imu]")
{
  // The body rolls about base_link at 3 Hz, and the unit is 0.3 m above it.
  constexpr double height{ 0.3 };
  constexpr double amplitude{ 0.03 };
  constexpr double frequency{ 2.0 * std::numbers::pi * 3.0 };
  constexpr double period{ 0.01 };
  constexpr double largest_sway{ amplitude * frequency * frequency * height };
  auto settings = settings_for(control::pose_at(0.0, 0.0, height));
  settings.yaw_acceleration_time_constant = 0.03;
  control::RawImuAdapter adapter{ settings };
  double largest_reading = 0.0;

  for (int index = 0; index < 200; ++index) {
    const double time = index * period;
    const double roll = amplitude * std::sin(frequency * time);
    const double roll_rate = amplitude * frequency * std::cos(frequency * time);
    const double roll_acceleration = -frequency * frequency * roll;
    const control::RawImuReading sample{ .specific_force = { 0.0,
                                           standard_gravity * std::sin(roll) - roll_acceleration * height,
                                           standard_gravity * std::cos(roll) - roll_rate * roll_rate * height },
      .angular_rate = { roll_rate, 0.0, 0.0 },
      .stamp = time };
    const auto reading = adapter.update(sample, std::nullopt);
    if (time > 0.5) { largest_reading = std::max(largest_reading, std::abs(reading.lateral_acceleration)); }
  }

  CHECK(largest_reading < 0.15 * largest_sway);
}

TEST_CASE("A raw IMU adapter states by how much its acceleration is later than its yaw rate", "[raw_imu]")
{
  // The yaw rate rises at 1 rad/s² at a constant speed: the acceleration across is the speed times the yaw rate.
  constexpr double speed = 4.0;
  constexpr double period = 0.01;
  auto settings = settings_for(control::pose_at(0.5, 0.0, 0.0));
  control::RawImuAdapter adapter{ settings };
  control::ImuReading reading;

  for (int index = 0; index < 50; ++index) {
    const double yaw_rate = index * period;
    const double yaw_acceleration = index > 0 ? 1.0 : 0.0;
    reading = adapter.update({ .specific_force = { -yaw_rate * yaw_rate * 0.5,
                                 speed * yaw_rate + yaw_acceleration * 0.5,
                                 standard_gravity },
                               .angular_rate = { 0.0, 0.0, yaw_rate },
                               .stamp = index * period },
      control::PlanarMotion{ .lateral_acceleration = speed * yaw_rate });
  }

  CHECK(reading.lateral_acceleration == Approx(speed * control::yaw_rate_of_lateral_acceleration(reading)).margin(0.06));
  CHECK(reading.lateral_acceleration < speed * reading.yaw_rate - 0.3);
}
