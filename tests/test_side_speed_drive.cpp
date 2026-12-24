#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "control/side_speed_drive.hpp"

using Catch::Approx;

namespace {
constexpr double plan_step = 0.1;
constexpr double period = 0.05;

// An MPC plan whose first step changes the speed from `speed` at `net_acceleration`, with `turn` as its yaw rate.
auto plan(double speed, double net_acceleration, double turn = 0.0) -> control::ControllerOutput
{
  control::ControllerOutput output;
  output.command = { .acceleration = net_acceleration + 0.3, .turn = turn };
  output.predicted_states = { { .speed = speed }, { .speed = speed + net_acceleration * plan_step } };
  return output;
}

auto request(const control::ControllerOutput& output, double measured_speed) -> control::DriveRequest
{
  return { .output = output, .measured = { .speed = measured_speed }, .plan_step = plan_step, .period = period };
}
}// namespace

TEST_CASE("Side speed drive: it starts at the measured speed and moves its setpoint by the planned net acceleration",
  "[side_speed_drive]")
{
  control::SideSpeedDrive drive{ {} };

  const auto command = drive.command(request(plan(2.0, 0.5), 2.0));

  CHECK(command.speed == Approx(2.0 + 0.5 * period));
  CHECK(command.acceleration == Approx(0.5));
}

TEST_CASE("Side speed drive: it passes the yaw rate of the plan", "[side_speed_drive]")
{
  control::SideSpeedDrive drive{ {} };

  CHECK(drive.command(request(plan(2.0, 0.0, 0.4), 2.0)).yaw_rate == Approx(0.4));
}

TEST_CASE("Side speed drive: it adds up its setpoint while the ground speed lags, so that the sides build the slip "
          "that their force needs",
  "[side_speed_drive]")
{
  control::SideSpeedDrive drive{ {} };

  control::SideDriveCommand command;
  for (int cycle = 0; cycle < 10; ++cycle) { command = drive.command(request(plan(2.0, 0.5), 2.0)); }

  CHECK(command.speed == Approx(2.0 + 10 * 0.5 * period));
}

TEST_CASE("Side speed drive: it keeps its setpoint within the slip lead of the measured ground speed",
  "[side_speed_drive]")
{
  control::SideSpeedDrive drive{ { .slip_lead = 0.6 } };

  control::SideDriveCommand command;
  for (int cycle = 0; cycle < 100; ++cycle) { command = drive.command(request(plan(1.0, 2.0), 1.0)); }

  CHECK(command.speed == Approx(1.6));
}

TEST_CASE("Side speed drive: a plan to brake after its setpoint reached the slip lead brakes from the lead at once",
  "[side_speed_drive]")
{
  control::SideSpeedDrive drive{ { .slip_lead = 0.6 } };
  for (int cycle = 0; cycle < 100; ++cycle) { drive.command(request(plan(1.0, 2.0), 1.0)); }

  const auto command = drive.command(request(plan(1.0, -2.0), 1.0));

  CHECK(command.speed == Approx(1.6 - 2.0 * period));
  CHECK(command.acceleration == Approx(-2.0));
}

TEST_CASE("Side speed drive: it keeps its setpoint within the slip lead below the measured ground speed",
  "[side_speed_drive]")
{
  control::SideSpeedDrive drive{ { .slip_lead = 0.6 } };

  control::SideDriveCommand command;
  for (int cycle = 0; cycle < 100; ++cycle) { command = drive.command(request(plan(3.0, -2.0), 3.0)); }

  CHECK(command.speed == Approx(2.4));
}

TEST_CASE("Side speed drive: it does not ask the sides to run backward", "[side_speed_drive]")
{
  control::SideSpeedDrive drive{ {} };

  const auto command = drive.command(request(plan(0.05, -3.0), 0.05));

  CHECK(command.speed == 0.0);
}

TEST_CASE("Side speed drive: without a plan it uses the commanded acceleration", "[side_speed_drive]")
{
  control::SideSpeedDrive drive{ {} };
  control::ControllerOutput fallback;
  fallback.command = { .acceleration = -1.0, .turn = 0.0 };

  const auto command = drive.command(request(fallback, 2.0));

  CHECK(command.speed == Approx(2.0 - 1.0 * period));
}

TEST_CASE("Side speed drive: after a reset it starts again at the measured speed", "[side_speed_drive]")
{
  control::SideSpeedDrive drive{ {} };
  for (int cycle = 0; cycle < 10; ++cycle) { drive.command(request(plan(2.0, 0.5), 2.0)); }

  drive.reset();

  CHECK(drive.command(request(plan(1.0, 0.0), 1.0)).speed == Approx(1.0));
}

TEST_CASE("Side speed drive: the brakes of a plan at rest take its setpoint to zero", "[side_speed_drive]")
{
  // Without sensors the vehicle holds on a speed that it carries on, while its sides still turn at the last setpoint.
  control::SideSpeedDrive drive{ {} };
  (void)drive.command(request(plan(1.0, 0.0), 1.0));
  auto hold = plan(0.0, 0.0);
  hold.command.acceleration = -3.0;

  control::SideDriveCommand command;
  for (int cycle = 0; cycle < 10; ++cycle) { command = drive.command(request(hold, 0.0)); }

  CHECK(command.speed == Approx(0.0).margin(1e-9));
}
