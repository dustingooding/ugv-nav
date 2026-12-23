#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <numbers>
#include <vector>

#include "sim/gnss_receiver.hpp"

using Catch::Approx;

namespace {
auto exact_receiver_spec() -> control::GnssSpec
{
  control::GnssSpec spec;
  spec.timing = { .rate = 10.0 };
  spec.fix = control::GnssFix::rtk_fixed;
  return spec;
}

constexpr double physics_dt{ 0.01 };

// The motion of a vehicle on level ground at `state`, with a speed to the left and a yaw rate.
auto on_level_ground(const control::VehicleState& state, double time, double lateral_velocity = 0.0, double yaw_rate = 0.0)
  -> sim::BodyMotion
{
  sim::BodyMotion motion{ .time = time, .angular_rate = { 0.0, 0.0, yaw_rate } };
  motion.pose.linear() = Eigen::AngleAxisd{ state.yaw, Eigen::Vector3d::UnitZ() }.toRotationMatrix();
  motion.pose.translation() = Eigen::Vector3d{ state.x, state.y, 0.0 };
  motion.velocity = motion.pose.linear() * Eigen::Vector3d{ state.speed, lateral_velocity, 0.0 };
  return motion;
}

// Drives the receiver with the vehicle on a straight line along the heading, every physics step to `end_time`.
auto drive_straight(sim::GnssReceiver& receiver,
  control::VehicleState state,
  double end_time) -> std::vector<control::GnssReading>
{
  std::vector<control::GnssReading> readings;
  for (double time = 0.0; time < end_time - 1e-9; time += physics_dt) {
    auto moved = state;
    moved.x += state.speed * std::cos(state.yaw) * time;
    moved.y += state.speed * std::sin(state.yaw) * time;
    receiver.update(on_level_ground(moved, time));
    for (auto& reading : receiver.arrived(time)) { readings.push_back(reading); }
  }
  return readings;
}
}// namespace

TEST_CASE("The receiver gives the position of its antenna in the map frame", "[gnss]")
{
  sim::GnssReceiver receiver{ exact_receiver_spec(), control::pose_at(1.0, 0.0, 2.0), 1 };
  receiver.update(on_level_ground({ .x = 10.0, .y = 5.0, .yaw = std::numbers::pi / 2.0, .speed = 0.0 }, 0.0));

  const auto readings = receiver.arrived(0.0);
  REQUIRE(readings.size() == 1);
  CHECK(readings[0].x == Approx(10.0));
  CHECK(readings[0].y == Approx(6.0));
}

TEST_CASE("The receiver gives the velocity of its antenna, with the turn of the vehicle", "[gnss]")
{
  sim::GnssReceiver receiver{ exact_receiver_spec(), control::pose_at(1.0, 0.0, 0.0), 1 };
  const double yaw_rate = 0.5;
  for (double time = 0.0; time < 0.1 + 1e-9; time += physics_dt) {
    receiver.update(on_level_ground({ .yaw = yaw_rate * time }, time, 0.0, yaw_rate));
  }

  const auto readings = receiver.arrived(0.1);
  REQUIRE(readings.size() == 2);
  // At the yaw of the second sample (0.05 rad), the antenna 1 m ahead moves to the left at 0.5 m/s.
  CHECK(readings[1].velocity_east == Approx(-0.5 * std::sin(0.05)).margin(0.01));
  CHECK(readings[1].velocity_north == Approx(0.5 * std::cos(0.05)).margin(0.01));
}

TEST_CASE("The receiver samples at its rate, and each fix arrives after its latency", "[gnss]")
{
  auto spec = exact_receiver_spec();
  spec.timing.latency = 0.05;
  sim::GnssReceiver receiver{ spec, control::pose_at(0.0, 0.0, 0.0), 1 };

  std::vector<double> arrivals;
  std::vector<double> stamps;
  for (double time = 0.0; time < 0.3 - 1e-9; time += physics_dt) {
    receiver.update(on_level_ground({ .x = time, .speed = 1.0 }, time));
    for (const auto& reading : receiver.arrived(time)) {
      arrivals.push_back(time);
      stamps.push_back(reading.stamp);
    }
  }

  REQUIRE(arrivals.size() == 3);
  CHECK(arrivals[0] == Approx(0.05));
  CHECK(arrivals[2] == Approx(0.25));
  CHECK(stamps[1] == Approx(0.1));
}

TEST_CASE("A fix states its kind and the deviation of the errors of that kind", "[gnss]")
{
  auto spec = exact_receiver_spec();
  spec.fix = control::GnssFix::rtk_float;
  spec.rtk_float = { .position = { .white = 0.03, .markov_deviation = 0.04, .markov_time = 60.0 },
    .velocity = { .white = 0.05 } };
  sim::GnssReceiver receiver{ spec, control::pose_at(0.0, 0.0, 0.0), 1 };
  receiver.update(on_level_ground({}, 0.0));

  const auto readings = receiver.arrived(0.0);
  REQUIRE(readings.size() == 1);
  CHECK(readings[0].fix == control::GnssFix::rtk_float);
  CHECK(readings[0].position_deviation == Approx(0.05));
  CHECK(readings[0].velocity_deviation == Approx(0.05));
}

TEST_CASE("The position error of a fix spreads by its stated deviation", "[gnss]")
{
  auto spec = exact_receiver_spec();
  spec.rtk_fixed = { .position = { .white = 0.05, .markov_deviation = 0.1, .markov_time = 2.0 }, .velocity = {} };
  sim::GnssReceiver receiver{ spec, control::pose_at(0.0, 0.0, 0.0), 3 };

  const auto readings = drive_straight(receiver, { .x = 0.0, .y = 0.0, .yaw = 0.0, .speed = 0.0 }, 400.0);
  double sum_of_squares = 0.0;
  for (const auto& reading : readings) { sum_of_squares += reading.y * reading.y; }
  const double spread = std::sqrt(sum_of_squares / static_cast<double>(readings.size()));

  CHECK(spread == Approx(readings.front().position_deviation).epsilon(0.15));
}

TEST_CASE("A reset of the receiver starts its errors and its stream again", "[gnss]")
{
  auto spec = exact_receiver_spec();
  spec.rtk_fixed.position = { .white = 0.1, .bias = 0.5 };
  sim::GnssReceiver receiver{ spec, control::pose_at(0.0, 0.0, 0.0), 5 };
  const auto first = drive_straight(receiver, {}, 0.5);
  receiver.reset();
  const auto second = drive_straight(receiver, {}, 0.5);

  REQUIRE(first.size() == second.size());
  CHECK(first.back().x == second.back().x);
}

TEST_CASE("The receiver gives the velocity of the vehicle at the time of the fix, with its slide", "[gnss]")
{
  sim::GnssReceiver receiver{ exact_receiver_spec(), control::pose_at(0.0, 0.0, 0.0), 1 };
  receiver.update(on_level_ground({ .speed = 2.0 }, 0.0));
  receiver.update(on_level_ground({ .x = 0.01, .speed = 3.0 }, 0.1, 0.4));

  const auto readings = receiver.arrived(0.1);
  REQUIRE(readings.size() == 2);
  CHECK(readings[1].velocity_east == Approx(3.0));
  CHECK(readings[1].velocity_north == Approx(0.4));
}

TEST_CASE("A jump fault moves the fixes by its offset while it lasts", "[gnss][fault]")
{
  sim::GnssReceiver receiver{ exact_receiver_spec(), Eigen::Isometry3d::Identity(), 1 };
  receiver.add_fault({ .kind = sim::GnssFaultKind::jump, .jump = { 1.0, -0.5 }, .start = 0.2, .end = 0.4 });

  const auto readings = drive_straight(receiver, { .speed = 0.0 }, 0.6);

  REQUIRE(readings.size() == 6);
  CHECK(readings[1].x == Approx(0.0).margin(1e-9));
  CHECK(readings[2].x == Approx(1.0));
  CHECK(readings[3].y == Approx(-0.5));
  CHECK(readings[4].x == Approx(0.0).margin(1e-9));
}

TEST_CASE("An outage fault gives no fixes while it lasts", "[gnss][fault]")
{
  sim::GnssReceiver receiver{ exact_receiver_spec(), Eigen::Isometry3d::Identity(), 1 };
  receiver.add_fault({ .kind = sim::GnssFaultKind::outage, .start = 0.2, .end = 0.5 });

  const auto readings = drive_straight(receiver, { .speed = 0.0 }, 0.8);

  // Fixes at 0.0, 0.1, 0.5, 0.6 and 0.7.
  CHECK(readings.size() == 5);
}

TEST_CASE("A fix fault gives fixes of its kind, with its errors, while it lasts", "[gnss][fault]")
{
  auto spec = exact_receiver_spec();
  spec.rtk_float.position = { .white = 0.3 };
  sim::GnssReceiver receiver{ spec, Eigen::Isometry3d::Identity(), 1 };
  receiver.add_fault({ .kind = sim::GnssFaultKind::fix, .fix = control::GnssFix::rtk_float, .start = 0.2, .end = 0.4 });

  const auto readings = drive_straight(receiver, { .speed = 0.0 }, 0.6);

  REQUIRE(readings.size() == 6);
  CHECK(readings[1].fix == control::GnssFix::rtk_fixed);
  CHECK(readings[2].fix == control::GnssFix::rtk_float);
  CHECK(readings[2].position_deviation == Approx(0.3));
  CHECK(readings[4].fix == control::GnssFix::rtk_fixed);
}

TEST_CASE("The receiver forgets its faults on reset", "[gnss][fault]")
{
  sim::GnssReceiver receiver{ exact_receiver_spec(), Eigen::Isometry3d::Identity(), 1 };
  receiver.add_fault({ .kind = sim::GnssFaultKind::outage, .start = 0.0, .end = 10.0 });

  receiver.reset();

  CHECK(drive_straight(receiver, { .speed = 0.0 }, 0.3).size() == 3);
}
