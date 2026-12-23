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

// The first reading of a unit on a body that keeps its attitude and its acceleration [m/s²] in the map frame.
auto steady_reading(const Eigen::Matrix3d& attitude,
  const Eigen::Vector3d& acceleration,
  const Eigen::Isometry3d& mount = Eigen::Isometry3d::Identity()) -> control::RawImuReading
{
  sim::ImuUnit unit{ exact_unit_spec(), mount, 1 };
  for (const double time : { 0.0, dt }) {
    sim::BodyMotion motion{ .time = time, .velocity = acceleration * time };
    motion.pose.linear() = attitude;
    unit.update(motion);
  }
  return unit.arrived(dt).at(0);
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
  const auto reading = steady_reading(Eigen::Matrix3d::Identity(), { 1.5, 0.0, 0.0 });

  CHECK(reading.specific_force.x() == Approx(1.5));
  CHECK(reading.specific_force.z() == Approx(standard_gravity));
}

TEST_CASE("An IMU unit on a body with its nose up reads the pull of gravity against it", "[imu_unit]")
{
  constexpr double slope = 0.1;

  const auto reading =
    steady_reading(Eigen::AngleAxisd(-slope, Eigen::Vector3d::UnitY()).toRotationMatrix(), Eigen::Vector3d::Zero());

  CHECK(reading.specific_force.x() == Approx(standard_gravity * std::sin(slope)));
  CHECK(reading.specific_force.z() == Approx(standard_gravity * std::cos(slope)));
}

TEST_CASE("An IMU unit reads in the axes of its mount", "[imu_unit]")
{
  Eigen::Isometry3d mount = Eigen::Isometry3d::Identity();
  mount.linear() = Eigen::AngleAxisd(std::numbers::pi / 2.0, Eigen::Vector3d::UnitZ()).toRotationMatrix();

  // A forward acceleration is on the −y axis of the unit.
  const auto reading = steady_reading(Eigen::Matrix3d::Identity(), { 1.5, 0.0, 0.0 }, mount);

  CHECK(reading.specific_force.y() == Approx(-1.5));
  CHECK(reading.specific_force.x() == Approx(0.0).margin(1e-9));
}

TEST_CASE("An IMU unit adds its errors and stamps each reading on its clock", "[imu_unit]")
{
  auto spec = exact_unit_spec();
  spec.acceleration.bias = 0.2;
  spec.clock.offset = 0.5;
  spec.timing.latency = 0.02;
  sim::ImuUnit unit{ spec, Eigen::Isometry3d::Identity(), 3 };

  unit.update(sim::BodyMotion{ .time = 1.0 - dt });
  unit.update(sim::BodyMotion{ .time = 1.0 });

  CHECK(unit.arrived(1.0).empty());
  const auto readings = unit.arrived(1.02);
  REQUIRE(readings.size() == 1);
  CHECK(readings[0].stamp == Approx(1.5));
  CHECK(readings[0].specific_force.x() != 0.0);
}
