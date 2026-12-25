#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <random>

#include <Eigen/Geometry>

#include "control/imu_mount.hpp"

using Catch::Approx;

namespace {
// The motion of base_link: its acceleration in its own axes, its yaw rate and its yaw acceleration.
struct BaseMotion
{
  Eigen::Vector3d acceleration;
  double yaw_rate{};
  double yaw_acceleration{};
};

// What an IMU at `mount` reads for that motion: the acceleration of the mount point, a + α × r + ω × (ω × r), and the
// angular rate, both in the axes of the IMU.
auto reading_at(const BaseMotion& motion, const Eigen::Isometry3d& mount) -> control::MountedImuReading
{
  const Eigen::Vector3d rate{ 0.0, 0.0, motion.yaw_rate };
  const Eigen::Vector3d angular_acceleration{ 0.0, 0.0, motion.yaw_acceleration };
  const Eigen::Vector3d lever = mount.translation();
  const Eigen::Vector3d at_mount =
    motion.acceleration + angular_acceleration.cross(lever) + rate.cross(rate.cross(lever));
  const Eigen::Matrix3d to_imu = mount.linear().transpose();
  return { .acceleration = to_imu * at_mount,
    .angular_rate = to_imu * rate,
    .longitudinal_gravity = -0.2,
    .lateral_gravity = 0.4,
    .normal_gravity = 9.7 };
}

auto mount_at(const Eigen::Vector3d& position, const Eigen::Matrix3d& rotation) -> Eigen::Isometry3d
{
  Eigen::Isometry3d mount = Eigen::Isometry3d::Identity();
  mount.translation() = position;
  mount.linear() = rotation;
  return mount;
}

auto tilted() -> Eigen::Matrix3d
{
  return (Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitZ()) * Eigen::AngleAxisd(-0.1, Eigen::Vector3d::UnitY())
          * Eigen::AngleAxisd(0.2, Eigen::Vector3d::UnitX()))
    .toRotationMatrix();
}

const BaseMotion turning{ .acceleration = { 0.5, 1.8, 0.0 }, .yaw_rate = 0.4, .yaw_acceleration = 0.9 };
}// namespace

TEST_CASE("IMU mount: a reading at base_link, in the axes of base_link, is the motion of base_link", "[imu_mount]")
{
  const auto mount = Eigen::Isometry3d::Identity();

  const auto reading = control::to_base_link(reading_at(turning, mount), mount, turning.yaw_acceleration);

  CHECK(reading.longitudinal_acceleration == Approx(0.5));
  CHECK(reading.lateral_acceleration == Approx(1.8));
  CHECK(reading.yaw_rate == Approx(0.4));
}

TEST_CASE("IMU mount: a mount turned a quarter turn left reads the forward acceleration on its negative y axis",
  "[imu_mount]")
{
  const auto mount = mount_at(Eigen::Vector3d::Zero(), Eigen::AngleAxisd(std::numbers::pi / 2.0, Eigen::Vector3d::UnitZ()).toRotationMatrix());

  const auto raw = reading_at({ .acceleration = { 1.0, 0.0, 0.0 } }, mount);

  CHECK(raw.acceleration.x() == Approx(0.0).margin(1e-12));
  CHECK(raw.acceleration.y() == Approx(-1.0));
}

TEST_CASE("IMU mount: in a known turn, a reading at a tilted mount ahead of and above base_link corrects to the motion "
          "of base_link",
  "[imu_mount]")
{
  const auto mount = mount_at({ 1.2, 0.3, 0.8 }, tilted());

  const auto reading = control::to_base_link(reading_at(turning, mount), mount, turning.yaw_acceleration);

  CHECK(reading.longitudinal_acceleration == Approx(0.5));
  CHECK(reading.lateral_acceleration == Approx(1.8));
  CHECK(reading.yaw_rate == Approx(0.4));
}

TEST_CASE("IMU mount: the reading of base_link has the filtered yaw acceleration", "[imu_mount]")
{
  const auto mount = mount_at({ 1.2, 0.3, 0.8 }, tilted());

  const auto reading = control::to_base_link(reading_at(turning, mount), mount, turning.yaw_acceleration);

  CHECK(reading.yaw_acceleration == Approx(0.9));
}

TEST_CASE("IMU mount: the gravity from the attitude passes through unchanged", "[imu_mount]")
{
  const auto mount = mount_at({ 1.2, 0.3, 0.8 }, tilted());

  const auto reading = control::to_base_link(reading_at(turning, mount), mount, turning.yaw_acceleration);

  CHECK(reading.longitudinal_gravity == Approx(-0.2));
  CHECK(reading.lateral_gravity == Approx(0.4));
  CHECK(reading.normal_gravity == Approx(9.7));
}

TEST_CASE("IMU mount: the yaw acceleration filter reads a steady change of yaw rate as its slope", "[imu_mount]")
{
  control::YawAccelerationFilter filter{ 0.1 };
  constexpr double dt = 0.05;
  double estimate = 0.0;

  for (int i = 0; i < 40; ++i) { estimate = filter.update(0.8 * i * dt, dt); }

  CHECK(estimate == Approx(0.8).epsilon(1e-3));
}

TEST_CASE("IMU mount: the yaw acceleration filter reads much less of the gyro noise than a raw derivative does",
  "[imu_mount]")
{
  control::YawAccelerationFilter filter{ 0.1 };
  constexpr double dt = 0.05;
  constexpr double noise = 0.01;
  double largest = 0.0;

  for (int i = 0; i < 100; ++i) {
    const double estimate = filter.update(i % 2 == 0 ? noise : -noise, dt);
    if (i > 20) { largest = std::max(largest, std::abs(estimate)); }
  }

  const double raw_derivative = 2.0 * noise / dt;
  CHECK(largest < 0.25 * raw_derivative);
}

TEST_CASE("IMU mount: after a reset the yaw acceleration filter starts from the next yaw rate", "[imu_mount]")
{
  control::YawAccelerationFilter filter{ 0.1 };
  filter.update(0.0, 0.05);

  filter.reset();

  CHECK(filter.update(0.5, 0.05) == Approx(0.0));
}

TEST_CASE("IMU mount: the yaw acceleration filter states the standard deviation of its output for white gyro noise",
  "[imu_mount]")
{
  constexpr double time_constant = 0.03;
  constexpr double dt = 0.01;
  constexpr double gyro_deviation = 0.002;
  control::YawAccelerationFilter filter{ time_constant };
  std::mt19937 random{ 3 };
  std::normal_distribution<double> gyro{ 0.0, gyro_deviation };
  double sum_of_squares = 0.0;
  constexpr int samples = 200000;
  filter.update(0.0, dt);

  for (int i = 0; i < samples; ++i) {
    const double estimate = filter.update(gyro(random), dt);
    sum_of_squares += estimate * estimate;
  }

  const double measured = std::sqrt(sum_of_squares / samples);
  CHECK(filter.deviation(gyro_deviation, dt) == Approx(measured).epsilon(0.02));
}

TEST_CASE("IMU mount: the lever arm of the mount adds the yaw acceleration deviation to the acceleration across it",
  "[imu_mount]")
{
  Eigen::Isometry3d mount = Eigen::Isometry3d::Identity();
  mount.translation() = Eigen::Vector3d{ 1.5, 0.2, 0.8 };

  const auto deviations = control::base_link_deviations(mount, { .acceleration = 0.05, .angular_rate = 0.002 }, 0.06);

  CHECK(deviations.longitudinal_acceleration == Approx(std::hypot(0.05, 0.06 * 0.2)));
  CHECK(deviations.lateral_acceleration == Approx(std::hypot(0.05, 0.06 * 1.5)));
  CHECK(deviations.yaw_rate == 0.002);
  CHECK(deviations.yaw_acceleration == 0.06);
}

TEST_CASE("IMU mount: an exact unit at base_link states no deviation", "[imu_mount]")
{
  const auto deviations = control::base_link_deviations(Eigen::Isometry3d::Identity(), {}, 0.0);

  CHECK(deviations.longitudinal_acceleration == 0.0);
  CHECK(deviations.lateral_acceleration == 0.0);
  CHECK(deviations.yaw_rate == 0.0);
  CHECK(deviations.yaw_acceleration == 0.0);
}

TEST_CASE("IMU mount: when the turn changes, the lateral acceleration is that of the yaw rate at its time",
  "[imu_mount]")
{
  // At a constant speed, the acceleration of base_link across is the speed times the yaw rate. The yaw rate swings from
  // left to right in 0.5 s, and the unit is 0.5 m ahead of base_link.
  constexpr double speed = 4.0;
  constexpr double dt = 0.01;
  constexpr double swing = -2.0;// [rad/s²]
  const auto mount = mount_at({ 0.5, 0.1, 0.2 }, tilted());
  control::MountedImuFilter filter{ 0.03 };
  double largest_error = 0.0;
  double largest_lag = 0.0;

  for (int sample = 0; sample < 100; ++sample) {
    const bool swinging = sample > 25 and sample <= 75;
    const double yaw_rate = 0.5 + swing * dt * std::clamp(sample - 25, 0, 50);
    const BaseMotion motion{ .acceleration = { 0.0, speed * yaw_rate, 0.0 },
      .yaw_rate = yaw_rate,
      .yaw_acceleration = swinging ? swing : 0.0 };
    const auto reading = filter.update(reading_at(motion, mount), mount, dt);
    CHECK(reading.yaw_rate == Approx(yaw_rate));
    largest_lag = std::max(largest_lag, std::abs(reading.lateral_acceleration - speed * reading.yaw_rate));
    const double yaw_rate_at_its_time = control::yaw_rate_of_lateral_acceleration(reading);
    largest_error = std::max(largest_error, std::abs(reading.lateral_acceleration - speed * yaw_rate_at_its_time));
  }

  CHECK(largest_lag > 0.2);
  CHECK(largest_error < 0.02);
}

TEST_CASE("IMU mount: the longitudinal acceleration is that of the last sample", "[imu_mount]")
{
  const auto mount = mount_at({ 0.5, 0.0, 0.2 }, Eigen::Matrix3d::Identity());
  control::MountedImuFilter filter{ 0.03 };
  filter.update(reading_at({}, mount), mount, 0.01);

  const auto reading = filter.update(reading_at({ .acceleration = { 2.0, 0.0, 0.0 } }, mount), mount, 0.01);

  CHECK(reading.longitudinal_acceleration == Approx(2.0));
}
