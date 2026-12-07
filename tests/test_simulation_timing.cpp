#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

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
  config.physics_dt = 0.01;
  config.control_period = 0.05;
  control::ClosedLoopSimulation simulation{ config, control::AckermannPlant{ {}, {} }, CountingController{} };
  simulation.command_heading_speed({ .heading = 0.0, .speed = 5.0 });

  while (simulation.time() < 1.0 - 1e-9) { simulation.step(); }

  CHECK(simulation.controller().calls == 20);
  CHECK(simulation.controller().last_elapsed == Catch::Approx(0.05));
  CHECK(simulation.plant().state().speed > 0.5);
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
