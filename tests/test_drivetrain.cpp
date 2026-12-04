#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "control/drivetrain.hpp"

using Catch::Approx;

namespace {
using control::AxleContacts;
using control::Differential;
using control::DrivenAxles;
using control::Drivetrain;

// 60 % of the weight on the front axle, on dry ground (μ = 0.9).
constexpr AxleContacts dry{ .front = { .load = 6.0, .grip = 5.4 }, .rear = { .load = 4.0, .grip = 3.6 } };
// The same loads with the rear axle on ice (μ = 0.1).
constexpr AxleContacts rear_on_ice{ .front = { .load = 6.0, .grip = 5.4 }, .rear = { .load = 4.0, .grip = 0.4 } };

auto all_wheel(Differential differential) -> Drivetrain
{
  return { .driven_axles = DrivenAxles::all, .center_differential = differential, .torque_bias_ratio = 3.0 };
}
}// namespace

TEST_CASE("Drivetrain: front-wheel drive applies all of the drive to the front axle", "[drivetrain]")
{
  const auto split = control::split_drive({ .driven_axles = DrivenAxles::front }, 2.0, dry);

  CHECK(split.front == Approx(2.0));
  CHECK(split.rear == Approx(0.0));
}

TEST_CASE("Drivetrain: rear-wheel drive applies all of the drive to the rear axle", "[drivetrain]")
{
  const auto split = control::split_drive({ .driven_axles = DrivenAxles::rear }, 2.0, dry);

  CHECK(split.front == Approx(0.0));
  CHECK(split.rear == Approx(2.0));
}

TEST_CASE("Drivetrain: an open center differential gives each axle half the drive, more than an axle on ice passes",
  "[drivetrain]")
{
  const auto split = control::split_drive(all_wheel(Differential::open), 2.0, rear_on_ice);

  CHECK(split.front == Approx(1.0));
  CHECK(split.rear == Approx(1.0));
}

TEST_CASE("Drivetrain: a locked center differential shares a light drive in proportion to the axle loads",
  "[drivetrain]")
{
  const auto split = control::split_drive(all_wheel(Differential::locked), 2.0, dry);

  CHECK(split.front == Approx(1.2));
  CHECK(split.rear == Approx(0.8));
}

TEST_CASE("Drivetrain: a locked center differential sends the drive an axle on ice cannot pass to the other axle",
  "[drivetrain]")
{
  const auto split = control::split_drive(all_wheel(Differential::locked), 5.0, rear_on_ice);

  CHECK(split.front == Approx(4.6));
  CHECK(split.rear == Approx(0.4));
}

TEST_CASE("Drivetrain: a locked center differential beyond the grip of both axles shares the excess by load",
  "[drivetrain]")
{
  const auto split = control::split_drive(all_wheel(Differential::locked), 10.0, dry);

  CHECK(split.front + split.rear == Approx(10.0));
  CHECK(split.front > dry.front.grip);
  CHECK(split.rear > dry.rear.grip);
  CHECK(split.front / split.rear == Approx(1.5));
}

TEST_CASE("Drivetrain: a limited-slip center differential shares the drive equally while both axles grip",
  "[drivetrain]")
{
  const auto split = control::split_drive(all_wheel(Differential::limited_slip), 0.6, rear_on_ice);

  CHECK(split.front == Approx(0.3));
  CHECK(split.rear == Approx(0.3));
}

TEST_CASE(
  "Drivetrain: a limited-slip center differential gives the gripping axle up to the torque bias ratio times the "
  "drive of the slipping axle",
  "[drivetrain]")
{
  const auto within_bias = control::split_drive(all_wheel(Differential::limited_slip), 1.2, rear_on_ice);
  CHECK(within_bias.front == Approx(0.8));
  CHECK(within_bias.rear == Approx(0.4));

  const auto beyond_bias = control::split_drive(all_wheel(Differential::limited_slip), 2.0, rear_on_ice);
  CHECK(beyond_bias.front == Approx(1.5));
  CHECK(beyond_bias.rear == Approx(0.5));
}

TEST_CASE("Drivetrain: drive braking is shared between the axles as the drive is", "[drivetrain]")
{
  const auto braking = control::split_drive(all_wheel(Differential::locked), -5.0, rear_on_ice);

  CHECK(braking.front == Approx(-4.6));
  CHECK(braking.rear == Approx(-0.4));
}

TEST_CASE("Drivetrain: the default is an all-wheel drive with a locked center differential", "[drivetrain]")
{
  const Drivetrain drivetrain{};

  CHECK(drivetrain.driven_axles == DrivenAxles::all);
  CHECK(drivetrain.center_differential == Differential::locked);
}
