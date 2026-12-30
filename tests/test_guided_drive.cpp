#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <numbers>

#include "control/guided_drive.hpp"

using Catch::Approx;

namespace {
constexpr double plan_step = 0.1;
constexpr double period = 0.05;

// An MPC plan whose first step goes from `from` to `to`.
auto plan(const control::VehicleState& from, const control::VehicleState& to) -> control::ControllerOutput
{
  control::ControllerOutput output;
  output.command = { .acceleration = 2.0, .turn = 0.1 };
  output.predicted_states = { from, to };
  return output;
}

auto request(const control::ControllerOutput& output, double measured_speed) -> control::DriveRequest
{
  return { .output = output, .measured = { .speed = measured_speed }, .plan_step = plan_step, .period = period };
}
}// namespace

TEST_CASE("Guided drive: it asks for the speed that the plan reaches at its first step", "[guided_drive]")
{
  control::GuidedDrive drive;
  const auto output = plan({ .speed = 3.0 }, { .speed = 3.4 });

  const auto command = drive.command(request(output, 2.9));

  CHECK(command.speed == Approx(3.4));
}

TEST_CASE("Guided drive: it asks for the yaw rate of the first step of the plan", "[guided_drive]")
{
  control::GuidedDrive drive;
  const auto output = plan({ .yaw = 0.2, .speed = 3.0 }, { .yaw = 0.25, .speed = 3.0 });

  const auto command = drive.command(request(output, 3.0));

  CHECK(command.yaw_rate == Approx(0.5));
}

TEST_CASE("Guided drive: a plan that turns through the back of the circle gives the short yaw rate", "[guided_drive]")
{
  control::GuidedDrive drive;
  const double pi = std::numbers::pi;
  const auto output = plan({ .yaw = pi - 0.02, .speed = 3.0 }, { .yaw = -pi + 0.03, .speed = 3.0 });

  const auto command = drive.command(request(output, 3.0));

  CHECK(command.yaw_rate == Approx(0.5));
}

TEST_CASE("Guided drive: without a plan, it asks for the measured speed moved by the command over one control period",
  "[guided_drive]")
{
  control::GuidedDrive drive;
  control::ControllerOutput output;
  output.command = { .acceleration = 2.0, .turn = 0.1 };

  const auto command = drive.command(request(output, 3.0));

  CHECK(command.speed == Approx(3.1));
  CHECK(command.yaw_rate == Approx(0.0).margin(1e-12));
}

namespace {
// An MPC plan of four steps whose speed rises by 0.4 m/s and whose yaw rises by 0.05, 0.1 and 0.2 rad in each step.
auto rising_plan() -> control::ControllerOutput
{
  control::ControllerOutput output;
  output.command = { .acceleration = 4.0, .turn = 0.1 };
  output.predicted_states = { { .yaw = 0.0, .speed = 3.0 },
    { .yaw = 0.05, .speed = 3.4 },
    { .yaw = 0.15, .speed = 3.8 },
    { .yaw = 0.35, .speed = 4.2 } };
  return output;
}
}// namespace

TEST_CASE("Guided drive: with a speed lead, it asks for the speed that the plan reaches that far ahead",
  "[guided_drive]")
{
  control::GuidedDrive drive{ { .speed_lead = 0.25, .yaw_rate_lead = 0.0 } };
  const auto output = rising_plan();

  const auto command = drive.command(request(output, 3.0));

  CHECK(command.speed == Approx(4.0));
}

TEST_CASE("Guided drive: a speed lead past the end of the plan asks for the last speed of the plan", "[guided_drive]")
{
  control::GuidedDrive drive{ { .speed_lead = 2.0, .yaw_rate_lead = 0.0 } };
  const auto output = rising_plan();

  const auto command = drive.command(request(output, 3.0));

  CHECK(command.speed == Approx(4.2));
}

TEST_CASE("Guided drive: with a yaw-rate lead, it asks for the yaw rate of the step of the plan at that lead",
  "[guided_drive]")
{
  control::GuidedDrive drive{ { .speed_lead = plan_step, .yaw_rate_lead = 0.15 } };
  const auto output = rising_plan();

  const auto command = drive.command(request(output, 3.0));

  CHECK(command.yaw_rate == Approx(1.0));
}

TEST_CASE("Guided drive: a plan that rolls backward asks for no speed", "[guided_drive]")
{
  control::GuidedDrive drive;
  const auto output = plan({ .speed = 0.0 }, { .speed = -0.3 });

  CHECK(drive.command(request(output, 0.0)).speed == 0.0);
}

TEST_CASE("Guided drive: without a plan, braking past rest asks for no speed", "[guided_drive]")
{
  control::GuidedDrive drive;
  control::ControllerOutput output;
  output.command = { .acceleration = -6.0, .turn = 0.0 };

  CHECK(drive.command(request(output, 0.1)).speed == 0.0);
}
