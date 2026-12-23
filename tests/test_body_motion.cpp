#include <cmath>
#include <vector>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "control/vehicle_body.hpp"
#include "sim/body_motion.hpp"
#include "sim/gnss_receiver.hpp"
#include "sim/imu_unit.hpp"

using Catch::Approx;
using control::standard_gravity;

namespace {

constexpr double dt{ 0.01 };

auto close(const Eigen::Vector3d& value, const Eigen::Vector3d& expected, double margin) -> bool
{
  return (value - expected).norm() < margin;
}

auto level_ground(double yaw) -> sim::ContactFrame
{
  return { .normal = Eigen::Vector3d::UnitZ(),
    .forward = { std::cos(yaw), std::sin(yaw), 0.0 },
    .left = { -std::sin(yaw), std::cos(yaw), 0.0 } };
}

// A body that drives at `speed` over a round hilltop of `radius` along x, at its top at time 0.
auto over_hilltop(double speed, double radius, double time) -> sim::BodyMotion
{
  const double angle = speed * time / radius;
  sim::BodyMotion motion{ .time = time };
  motion.pose.linear() = Eigen::AngleAxisd{ angle, Eigen::Vector3d::UnitY() }.toRotationMatrix();
  motion.pose.translation() = radius * Eigen::Vector3d{ std::sin(angle), 0.0, std::cos(angle) };
  motion.velocity = speed * motion.pose.linear().col(0);
  motion.angular_rate = { 0.0, speed / radius, 0.0 };
  return motion;
}

auto exact_unit(const Eigen::Isometry3d& mount, double rate = 100.0) -> sim::ImuUnit
{
  return sim::ImuUnit{ { .timing = { .rate = rate } }, mount, 1 };
}

}// namespace

TEST_CASE("Body motion: a body on the ground moves along the ground and turns with it", "[body_motion]")
{
  constexpr double yaw_rate{ 0.5 };
  sim::BodyMotionTracker tracker;

  tracker.update({ .x = 0.0, .y = 0.0, .yaw = 0.0, .speed = 2.0 }, 0.1, level_ground(0.0), 3.0, {}, 0.0);
  const double yaw = yaw_rate * dt;
  const auto motion =
    tracker.update({ .x = 0.02, .y = 0.0, .yaw = yaw, .speed = 2.0 }, 0.1, level_ground(yaw), 3.0, {}, dt);

  CHECK(close(motion.pose.translation(), { 0.02, 0.0, 3.0 }, 1e-12));
  CHECK(close(motion.pose.linear().transpose() * motion.velocity, { 2.0, 0.1, 0.0 }, 1e-12));
  CHECK(close(motion.angular_rate, { 0.0, 0.0, yaw_rate }, 1e-9));
}

TEST_CASE("Body motion: the tilt of the body moves a point above base_link", "[body_motion]")
{
  sim::BodyMotionTracker tracker;

  const auto motion = tracker.update({}, 0.0, level_ground(0.0), 0.0, { .pitch = 0.1, .roll = 0.0 }, 0.0);

  // The nose goes down, so the point goes forward.
  CHECK((motion.pose * Eigen::Vector3d{ 0.0, 0.0, 2.0 }).x() == Approx(2.0 * std::sin(0.1)));
}

TEST_CASE("Body motion: the IMU unit at rest reads the push of the ground", "[body_motion][imu_unit]")
{
  auto unit = exact_unit(Eigen::Isometry3d::Identity());

  for (int step = 0; step <= 2; ++step) { unit.update(sim::BodyMotion{ .time = step * dt }); }
  const auto readings = unit.arrived(2 * dt);

  REQUIRE(readings.size() == 2);
  CHECK(close(readings.back().specific_force, { 0.0, 0.0, standard_gravity }, 1e-9));
  CHECK(close(readings.back().angular_rate, Eigen::Vector3d::Zero(), 1e-9));
}

TEST_CASE("Body motion: the IMU unit reads less weight on a hilltop, by the speed squared over the radius at its mount",
  "[body_motion][imu_unit]")
{
  constexpr double speed{ 5.0 };
  constexpr double radius{ 20.0 };
  constexpr double mount_height{ 1.0 };
  Eigen::Isometry3d mount{ Eigen::Translation3d{ 0.0, 0.0, mount_height } };
  auto unit = exact_unit(mount);

  for (int step = 0; step <= 3; ++step) { unit.update(over_hilltop(speed, radius, step * dt)); }
  const auto readings = unit.arrived(3 * dt);

  REQUIRE_FALSE(readings.empty());
  const double turn_rate = speed / radius;
  CHECK(readings.back().specific_force.z()
        == Approx(standard_gravity - turn_rate * turn_rate * (radius + mount_height)).margin(1e-3));
  CHECK(readings.back().angular_rate.y() == Approx(turn_rate).margin(1e-9));
}

TEST_CASE("Body motion: an IMU unit slower than the physics averages over its own period", "[body_motion][imu_unit]")
{
  auto unit = exact_unit(Eigen::Isometry3d::Identity(), 50.0);
  // The speed changes only in every second step.
  for (int step = 0; step <= 4; ++step) {
    unit.update(sim::BodyMotion{ .time = step * dt, .velocity = { 0.02 * ((step + 1) / 2), 0.0, 0.0 } });
  }

  const auto readings = unit.arrived(4 * dt);

  REQUIRE(readings.size() == 2);
  CHECK(readings[0].specific_force.x() == Approx(1.0));
  CHECK(readings[1].specific_force.x() == Approx(1.0));
}

TEST_CASE("Body motion: the GNSS receiver reads the antenna in space", "[body_motion][gnss]")
{
  const Eigen::Vector3d antenna{ 0.5, 0.0, 2.0 };
  sim::GnssReceiver receiver{ { .timing = { .rate = 100.0 }, .fix = control::GnssFix::rtk_fixed },
    Eigen::Isometry3d{ Eigen::Translation3d{ antenna } },
    1 };
  const auto motion = over_hilltop(4.0, 30.0, 0.5);

  receiver.update(motion);
  const auto readings = receiver.arrived(motion.time);

  REQUIRE(readings.size() == 1);
  const auto& fix = readings.front();
  REQUIRE(fix.vertical);
  CHECK(close({ fix.x, fix.y, fix.vertical->z }, motion.pose * antenna, 1e-9));
  CHECK(close({ fix.velocity_east, fix.velocity_north, fix.vertical->velocity_up }, motion.velocity_of(antenna), 1e-9));
}

TEST_CASE("Body motion: the vertical part of a fix is less exact than the horizontal part", "[body_motion][gnss]")
{
  control::GnssSpec spec{ .timing = { .rate = 100.0 }, .fix = control::GnssFix::rtk_fixed };
  spec.rtk_fixed = { .position = { .white = 0.01 }, .velocity = { .white = 0.03 } };
  sim::GnssReceiver receiver{ spec, Eigen::Isometry3d::Identity(), 1 };
  constexpr int fixes{ 2000 };
  double squares_east = 0.0;
  double squares_up = 0.0;

  for (int step = 0; step < fixes; ++step) { receiver.update(sim::BodyMotion{ .time = step * dt }); }
  const auto readings = receiver.arrived(fixes * dt);

  REQUIRE(readings.size() == fixes);
  for (const auto& fix : readings) {
    squares_east += fix.x * fix.x / fixes;
    squares_up += fix.vertical->z * fix.vertical->z / fixes;
  }
  CHECK(readings.front().vertical->position_deviation == Approx(1.5 * readings.front().position_deviation));
  CHECK(std::sqrt(squares_east) == Approx(readings.front().position_deviation).epsilon(0.05));
  CHECK(std::sqrt(squares_up) == Approx(readings.front().vertical->position_deviation).epsilon(0.05));
}
