#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <stdexcept>

#include "control/ackermann_plant.hpp"
#include "control/closed_loop_simulation.hpp"
#include "control/skid_steer_plant.hpp"
#include "control/track_speed_drive.hpp"

namespace {
// Records each call. It shows that any TrackingController can be injected.
struct CountingController
{
  int calls{ 0 };
  double last_elapsed{ 0.0 };

  auto compute(const control::ControlRequest& request) -> control::ControllerOutput
  {
    ++calls;
    last_elapsed = request.elapsed;
    return control::ControllerOutput{ .command = { .acceleration = 1.0, .turn = 0.0 } };
  }
  void reset() { calls = 0; }
  [[nodiscard]] auto horizon_steps() const -> int { return 5; }
  [[nodiscard]] auto step_dt() const -> double { return 0.1; }
};
static_assert(control::TrackingController<CountingController>);

// Turns while it speeds up, and keeps the drive that each request carries.
struct DriveRecordingController
{
  std::optional<control::DriveMeasurement> last_drive;

  auto compute(const control::ControlRequest& request) -> control::ControllerOutput
  {
    last_drive = request.drive;
    return control::ControllerOutput{ .command = { .acceleration = 1.0, .turn = 0.5 } };
  }
  void reset() { last_drive.reset(); }
  [[nodiscard]] auto horizon_steps() const -> int { return 5; }
  [[nodiscard]] auto step_dt() const -> double { return 0.1; }
};
static_assert(control::TrackingController<DriveRecordingController>);
}// namespace

TEST_CASE("The simulation runs the injected controller at its control period and applies its command", "[simulation]")
{
  control::SimulationConfig config;
  config.max_physics_dt = 0.01;
  config.control_period = 0.05;
  control::ClosedLoopSimulation simulation{ config, control::AckermannPlant{ {}, {} }, CountingController{} };
  simulation.command_heading_speed({ .heading = 0.0, .speed = 5.0 });

  while (simulation.time() < 1.0 - 1e-9) { simulation.step(); }

  CHECK(simulation.controller().calls == 20);
  CHECK(simulation.controller().last_elapsed == Catch::Approx(0.05));
  CHECK(simulation.plant().state().speed > 0.5);
}

TEST_CASE("The simulation runs the controller at a control period shorter than the longest physics step", "[simulation]")
{
  control::SimulationConfig config;
  config.max_physics_dt = 0.01;
  config.control_period = 0.001;
  control::ClosedLoopSimulation simulation{ config, control::AckermannPlant{ {}, {} }, CountingController{} };
  simulation.command_heading_speed({ .heading = 0.0, .speed = 5.0 });

  while (simulation.time() < 1.0 - 1e-9) { simulation.step(); }

  CHECK(simulation.physics_dt() == Catch::Approx(0.001));
  CHECK(simulation.controller().calls == 1000);
  CHECK(simulation.controller().last_elapsed == Catch::Approx(0.001));
}

TEST_CASE("The simulation divides a control period into whole physics steps no longer than the longest step",
  "[simulation]")
{
  control::SimulationConfig config;
  config.max_physics_dt = 0.01;
  config.control_period = 0.025;
  control::ClosedLoopSimulation simulation{ config, control::AckermannPlant{ {}, {} }, CountingController{} };
  simulation.command_heading_speed({ .heading = 0.0, .speed = 5.0 });

  while (simulation.time() < 1.0 - 1e-9) { simulation.step(); }

  CHECK(simulation.physics_dt() == Catch::Approx(0.025 / 3.0));
  CHECK(simulation.control_interval_steps() == 3);
  CHECK(simulation.controller().calls == 40);
  CHECK(simulation.controller().last_elapsed == Catch::Approx(0.025));
}

TEST_CASE("A change of the control period during a run keeps the simulation time continuous", "[simulation]")
{
  control::SimulationConfig config;
  config.control_period = 0.05;
  control::ClosedLoopSimulation simulation{ config, control::AckermannPlant{ {}, {} }, CountingController{} };
  simulation.command_heading_speed({ .heading = 0.0, .speed = 5.0 });
  while (simulation.time() < 1.0 - 1e-9) { simulation.step(); }

  config.control_period = 0.002;
  simulation.set_config(config);
  CHECK(simulation.time() == Catch::Approx(1.0));
  for (int step = 0; step < 10; ++step) { simulation.step(); }

  CHECK(simulation.time() == Catch::Approx(1.02));
  CHECK(simulation.controller().last_elapsed == Catch::Approx(0.002));
}

TEST_CASE("The physics step is the longest step when it divides the control period", "[simulation]")
{
  CHECK(control::physics_step_for(0.05, 0.01) == Catch::Approx(0.01));
  CHECK(control::physics_step_for(1.0 / 30.0, 0.01) == Catch::Approx(1.0 / 120.0));
}

TEST_CASE("The physics step refuses a control period or a longest step that is not positive", "[simulation]")
{
  CHECK_THROWS_AS(control::physics_step_for(0.0, 0.01), std::invalid_argument);
  CHECK_THROWS_AS(control::physics_step_for(0.05, 0.0), std::invalid_argument);
}

TEST_CASE("The simulation gives the controller the drive of each track of a plant that senses them", "[simulation]")
{
  control::SimulationConfig config;
  config.noise.drive = 0.0;
  control::ClosedLoopSimulation simulation{ config,
    control::SkidSteerPlant{ {}, {} },
    DriveRecordingController{},
    control::TrackSpeedDrive{ {} } };
  simulation.command_heading_speed({ .heading = 0.0, .speed = 2.0 });

  while (simulation.time() < 2.0 - 1e-9) { simulation.step(); }

  const auto& drive = simulation.controller().last_drive;
  REQUIRE(drive.has_value());
  REQUIRE(drive->tracks.has_value());
  CHECK(drive->tracks->left + drive->tracks->right == Catch::Approx(drive->value).margin(1e-9));
  CHECK(drive->tracks->right > drive->tracks->left);
}
