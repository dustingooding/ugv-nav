#include <cmath>
#include <vector>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "control/chassis.hpp"
#include "control/vehicle_state.hpp"
#include "sim/body_attitude.hpp"
#include "sim/imu_unit.hpp"

using Catch::Approx;
using control::standard_gravity;

namespace {
constexpr double dt = 0.01;

auto exact_unit_spec() -> control::ImuSpec
{
  return { .timing = { .rate = 100.0 } };
}

auto level_truth(const Eigen::Vector3d& acceleration) -> control::MountedImuReading
{
  return { .acceleration = acceleration, .angular_rate = Eigen::Vector3d::Zero() };
}
}// namespace

TEST_CASE("A body settles at its gradient times a steady acceleration", "[body_attitude]")
{
  sim::BodyAttitude body{ { .pitch_gradient = 0.01, .roll_gradient = 0.02, .frequency = 2.0, .damping = 0.5 } };

  sim::BodyTilt tilt;
  for (int step = 0; step < 500; ++step) { tilt = body.update(2.0, 1.0, dt); }

  // Forward acceleration lifts the nose (a negative pitch); a turn to the left rolls the body to the right.
  CHECK(tilt.pitch == Approx(-0.02).epsilon(0.01));
  CHECK(tilt.roll == Approx(0.02).epsilon(0.01));
  CHECK(tilt.pitch_rate == Approx(0.0).margin(1e-4));
}

TEST_CASE("A body overshoots a step of acceleration when it is lightly damped", "[body_attitude]")
{
  sim::BodyAttitude body{ { .pitch_gradient = 0.01, .roll_gradient = 0.0, .frequency = 2.0, .damping = 0.2 } };

  double most_pitch = 0.0;
  for (int step = 0; step < 100; ++step) { most_pitch = std::min(most_pitch, body.update(2.0, 0.0, dt).pitch); }

  CHECK(most_pitch < -0.025);
}

TEST_CASE("An IMU unit reads the specific force: its acceleration minus gravity", "[imu_unit]")
{
  sim::ImuUnit unit{ exact_unit_spec(), Eigen::Isometry3d::Identity(), 1 };

  unit.update(level_truth({ 1.5, 0.0, 0.0 }), {}, 0.0);
  const auto readings = unit.arrived(0.0);

  REQUIRE(readings.size() == 1);
  CHECK(readings[0].specific_force.x() == Approx(1.5));
  CHECK(readings[0].specific_force.z() == Approx(standard_gravity));
}

TEST_CASE("An IMU unit on a slope reads the pull of the slope against it", "[imu_unit]")
{
  sim::ImuUnit unit{ exact_unit_spec(), Eigen::Isometry3d::Identity(), 1 };
  constexpr double slope = 0.1;
  auto truth = level_truth(Eigen::Vector3d::Zero());
  truth.longitudinal_gravity = standard_gravity * std::sin(slope);
  truth.normal_gravity = standard_gravity * std::cos(slope);

  unit.update(truth, {}, 0.0);
  const auto reading = unit.arrived(0.0).at(0);

  CHECK(reading.specific_force.x() == Approx(-standard_gravity * std::sin(slope)));
  CHECK(reading.specific_force.z() == Approx(standard_gravity * std::cos(slope)));
}

TEST_CASE("An IMU unit reads the pitch of the body as a tilt and its rate on the gyro", "[imu_unit]")
{
  // The nose lifts by 0.02 rad: gravity, fixed in the world, pulls back along the body.
  sim::ImuUnit unit{ exact_unit_spec(), Eigen::Isometry3d::Identity(), 1 };

  unit.update(level_truth(Eigen::Vector3d::Zero()), { .pitch = -0.02, .pitch_rate = -0.1 }, 0.0);
  const auto reading = unit.arrived(0.0).at(0);

  CHECK(reading.specific_force.x() == Approx(standard_gravity * std::sin(0.02)));
  CHECK(reading.angular_rate.y() == Approx(-0.1));
}

TEST_CASE("An IMU unit reads in the axes of its mount", "[imu_unit]")
{
  Eigen::Isometry3d mount = Eigen::Isometry3d::Identity();
  mount.linear() = Eigen::AngleAxisd(std::numbers::pi / 2.0, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  sim::ImuUnit unit{ exact_unit_spec(), mount, 1 };
  // The truth is in the axes of the unit: a forward acceleration is on its −y axis.
  auto truth = level_truth({ 0.0, -1.5, 0.0 });
  truth.angular_rate = { 0.0, 0.0, 0.3 };

  unit.update(truth, {}, 0.0);
  const auto reading = unit.arrived(0.0).at(0);

  CHECK(reading.specific_force.y() == Approx(-1.5));
  CHECK(reading.specific_force.x() == Approx(0.0).margin(1e-9));
  CHECK(reading.angular_rate.z() == Approx(0.3));
}

TEST_CASE("An IMU unit adds its errors and stamps each reading on its clock", "[imu_unit]")
{
  auto spec = exact_unit_spec();
  spec.acceleration.bias = 0.2;
  spec.clock.offset = 0.5;
  spec.timing.latency = 0.02;
  sim::ImuUnit unit{ spec, Eigen::Isometry3d::Identity(), 3 };

  unit.update(level_truth(Eigen::Vector3d::Zero()), {}, 1.0);

  CHECK(unit.arrived(1.0).empty());
  const auto readings = unit.arrived(1.02);
  REQUIRE(readings.size() == 1);
  CHECK(readings[0].stamp == Approx(1.5));
  CHECK(readings[0].specific_force.x() != 0.0);
}

TEST_CASE("An IMU unit reads the pitch rate of the ground as the vehicle drives over a crest", "[imu_unit]")
{
  // The ground under the vehicle pitches nose down at 0.1 rad/s.
  sim::ImuUnit unit{ exact_unit_spec(), Eigen::Isometry3d::Identity(), 1 };
  constexpr double pitch_rate = 0.1;
  std::vector<control::RawImuReading> readings;
  for (int step = 0; step <= 10; ++step) {
    const double time = dt * step;
    const Eigen::Matrix3d ground = Eigen::AngleAxisd(pitch_rate * time, Eigen::Vector3d::UnitY()).toRotationMatrix();
    unit.update(level_truth(Eigen::Vector3d::Zero()), {}, time, ground);
    for (const auto& reading : unit.arrived(time)) { readings.push_back(reading); }
  }

  REQUIRE(readings.size() == 11);
  CHECK(readings.back().angular_rate.y() == Approx(pitch_rate).epsilon(1e-3));
  CHECK(readings.back().angular_rate.x() == Approx(0.0).margin(1e-6));
}
