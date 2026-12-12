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
