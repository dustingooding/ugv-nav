#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

#include "control/track_speed_drive.hpp"
#include "sim/ackermann_plant.hpp"
#include "sim/closed_loop_simulation.hpp"
#include "sim/skid_steer_plant.hpp"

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

// Issues an acceleration that names the command: 100 times the count of resets, plus the count of calls since the last
// reset. It shows when each command reaches the plant.
struct NumberingController
{
  int calls{ 0 };
  int resets{ 0 };

  auto compute(const control::ControlRequest&) -> control::ControllerOutput
  {
    ++calls;
    return control::ControllerOutput{ .command = { .acceleration = 100.0 * resets + calls, .turn = 0.0 } };
  }
  void reset()
  {
    calls = 0;
    ++resets;
  }
  [[nodiscard]] auto horizon_steps() const -> int { return 5; }
  [[nodiscard]] auto step_dt() const -> double { return 0.1; }
};
static_assert(control::TrackingController<NumberingController>);

// Keeps the x position of each measured state that the controller reads.
struct PositionRecordingController
{
  std::vector<double> seen_x;

  auto compute(const control::ControlRequest& request) -> control::ControllerOutput
  {
    seen_x.push_back(request.state.x);
    return control::ControllerOutput{ .command = { .acceleration = 0.5, .turn = 0.1 } };
  }
  void reset() { seen_x.clear(); }
  [[nodiscard]] auto horizon_steps() const -> int { return 5; }
  [[nodiscard]] auto step_dt() const -> double { return 0.1; }
};
static_assert(control::TrackingController<PositionRecordingController>);

struct RequestTimes
{
  double time{};
  double measured_at{};
};

// Keeps the time of the cycle and the time of the measurement of each request.
struct TimeRecordingController
{
  std::vector<RequestTimes> requests;

  auto compute(const control::ControlRequest& request) -> control::ControllerOutput
  {
    requests.push_back({ .time = request.time, .measured_at = request.measured_at });
    return control::ControllerOutput{ .command = { .acceleration = 0.5, .turn = 0.0 } };
  }
  void reset() { requests.clear(); }
  [[nodiscard]] auto horizon_steps() const -> int { return 5; }
  [[nodiscard]] auto step_dt() const -> double { return 0.1; }
};
static_assert(control::TrackingController<TimeRecordingController>);

struct TruePosition
{
  double time{};
  double x{};
};

// Steps the simulation to the end time, and records the true x position of the plant at the start of each step.
template<typename Simulation>
auto record_true_positions(Simulation& simulation, double end_time) -> std::vector<TruePosition>
{
  std::vector<TruePosition> positions;
  while (simulation.time() < end_time - 1e-9) {
    positions.push_back({ .time = simulation.time(), .x = simulation.plant().state().x });
    simulation.step();
  }
  return positions;
}

auto true_position_at(const std::vector<TruePosition>& positions, double time) -> double
{
  const auto found = std::ranges::find_if(
    positions, [time](const TruePosition& position) { return std::abs(position.time - time) < 1e-9; });
  REQUIRE(found != positions.end());
  return found->x;
}

struct AppliedChange
{
  double time{};
  double acceleration{};
};

// Steps the simulation to the end time, and records each change of the command that the plant applies, with the time
// of the step that first applies it.
template<typename Simulation>
auto record_applied_changes(Simulation& simulation, double end_time) -> std::vector<AppliedChange>
{
  std::vector<AppliedChange> changes;
  double applied = simulation.drive_command().acceleration;
  while (simulation.time() < end_time - 1e-9) {
    const double step_time = simulation.time();
    simulation.step();
    if (simulation.drive_command().acceleration != applied) {
      applied = simulation.drive_command().acceleration;
      changes.push_back({ .time = step_time, .acceleration = applied });
    }
  }
  return changes;
}
}// namespace

TEST_CASE("The simulation runs the injected controller at its control period and applies its command", "[simulation]")
{
  sim::SimulationConfig config;
  config.max_physics_dt = 0.01;
  config.control_period = 0.05;
  sim::ClosedLoopSimulation simulation{ config, sim::AckermannPlant{ {}, {} }, CountingController{} };
  simulation.command_heading_speed({ .heading = 0.0, .speed = 5.0 });

  while (simulation.time() < 1.0 - 1e-9) { simulation.step(); }

  CHECK(simulation.controller().calls == 20);
  CHECK(simulation.controller().last_elapsed == Catch::Approx(0.05));
  CHECK(simulation.plant().state().speed > 0.5);
}

TEST_CASE("The simulation runs the controller at a control period shorter than the longest physics step", "[simulation]")
{
  sim::SimulationConfig config;
  config.max_physics_dt = 0.01;
  config.control_period = 0.001;
  sim::ClosedLoopSimulation simulation{ config, sim::AckermannPlant{ {}, {} }, CountingController{} };
  simulation.command_heading_speed({ .heading = 0.0, .speed = 5.0 });

  while (simulation.time() < 1.0 - 1e-9) { simulation.step(); }

  CHECK(simulation.physics_dt() == Catch::Approx(0.001));
  CHECK(simulation.controller().calls == 1000);
  CHECK(simulation.controller().last_elapsed == Catch::Approx(0.001));
}

TEST_CASE("The simulation divides a control period into whole physics steps no longer than the longest step",
  "[simulation]")
{
  sim::SimulationConfig config;
  config.max_physics_dt = 0.01;
  config.control_period = 0.025;
  sim::ClosedLoopSimulation simulation{ config, sim::AckermannPlant{ {}, {} }, CountingController{} };
  simulation.command_heading_speed({ .heading = 0.0, .speed = 5.0 });

  while (simulation.time() < 1.0 - 1e-9) { simulation.step(); }

  CHECK(simulation.physics_dt() == Catch::Approx(0.025 / 3.0));
  CHECK(simulation.control_interval_steps() == 3);
  CHECK(simulation.controller().calls == 40);
  CHECK(simulation.controller().last_elapsed == Catch::Approx(0.025));
}

TEST_CASE("A change of the control period during a run keeps the simulation time continuous", "[simulation]")
{
  sim::SimulationConfig config;
  config.control_period = 0.05;
  sim::ClosedLoopSimulation simulation{ config, sim::AckermannPlant{ {}, {} }, CountingController{} };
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
  CHECK(sim::physics_step_for(0.05, 0.01) == Catch::Approx(0.01));
  CHECK(sim::physics_step_for(1.0 / 30.0, 0.01) == Catch::Approx(1.0 / 120.0));
}

TEST_CASE("The physics step refuses a control period or a longest step that is not positive", "[simulation]")
{
  CHECK_THROWS_AS(sim::physics_step_for(0.0, 0.01), std::invalid_argument);
  CHECK_THROWS_AS(sim::physics_step_for(0.05, 0.0), std::invalid_argument);
}

TEST_CASE("The controller is told the time of the cycle and the time of the measurement that it reads",
  "[simulation]")
{
  sim::SimulationConfig config;
  config.control_period = 0.05;
  config.sensing_delay = 0.02;
  sim::ClosedLoopSimulation simulation{ config, sim::AckermannPlant{ {}, {} }, TimeRecordingController{} };
  simulation.command_heading_speed({ .heading = 0.0, .speed = 5.0 });

  while (simulation.time() < 0.2 - 1e-9) { simulation.step(); }

  const auto& requests = simulation.controller().requests;
  REQUIRE(requests.size() == 4);
  CHECK(requests[0].time == Catch::Approx(0.0).margin(1e-9));
  CHECK(requests[0].measured_at == Catch::Approx(0.0).margin(1e-9));
  for (std::size_t cycle = 1; cycle < requests.size(); ++cycle) {
    const double cycle_time = 0.05 * static_cast<double>(cycle);
    CHECK(requests[cycle].time == Catch::Approx(cycle_time));
    CHECK(requests[cycle].measured_at == Catch::Approx(cycle_time - 0.02));
  }
}

TEST_CASE("With a sensing delay, the guidance times each waypoint at the time of the measurement", "[simulation]")
{
  sim::SimulationConfig config;
  config.control_period = 0.05;
  config.sensing_delay = 0.2;
  sim::ClosedLoopSimulation simulation{ config, sim::AckermannPlant{ {}, {} }, CountingController{} };
  simulation.reset({ .speed = 5.0 });
  simulation.follow_waypoints({ { 0.0, 0.0 }, { 20.0, 0.0 }, { 40.0, 0.0 } }, control::PathClosure::open);

  while (simulation.time() < 6.0 - 1e-9) { simulation.step(); }

  const auto& scored = simulation.mission()->history();
  const auto& guided = simulation.guidance().mission()->history();
  REQUIRE(scored.size() >= 2);
  REQUIRE(guided.size() >= 2);
  CHECK(guided[1].index == scored[1].index);
  CHECK(guided[1].time == Catch::Approx(scored[1].time).margin(config.control_period + 1e-9));
}

TEST_CASE("Without an actuation delay, the plant applies each command in the step that the controller issues it",
  "[simulation]")
{
  sim::SimulationConfig config;
  sim::ClosedLoopSimulation simulation{ config, sim::AckermannPlant{ {}, {} }, NumberingController{} };
  simulation.command_heading_speed({ .heading = 0.0, .speed = 5.0 });

  const auto changes = record_applied_changes(simulation, 0.12);

  REQUIRE(changes.size() == 3);
  CHECK(changes[0].time == Catch::Approx(0.0).margin(1e-9));
  CHECK(changes[1].time == Catch::Approx(0.05));
  CHECK(changes[2].time == Catch::Approx(0.10));
}

TEST_CASE("A command reaches the plant one actuation delay after the controller issues it", "[simulation]")
{
  sim::SimulationConfig config;
  config.control_period = 0.05;
  config.actuation_delay = 0.02;
  sim::ClosedLoopSimulation simulation{ config, sim::AckermannPlant{ {}, {} }, NumberingController{} };
  simulation.command_heading_speed({ .heading = 0.0, .speed = 5.0 });

  const auto changes = record_applied_changes(simulation, 0.12);

  REQUIRE(changes.size() == 2);
  CHECK(changes[0].time == Catch::Approx(0.02));
  CHECK(changes[0].acceleration == Catch::Approx(1.0));
  CHECK(changes[1].time == Catch::Approx(0.07));
  CHECK(changes[1].acceleration == Catch::Approx(2.0));
}

TEST_CASE("An actuation delay longer than the control period keeps the commands in flight in their order",
  "[simulation]")
{
  sim::SimulationConfig config;
  config.control_period = 0.05;
  config.actuation_delay = 0.125;
  sim::ClosedLoopSimulation simulation{ config, sim::AckermannPlant{ {}, {} }, NumberingController{} };
  simulation.command_heading_speed({ .heading = 0.0, .speed = 5.0 });

  const auto changes = record_applied_changes(simulation, 0.26);

  CHECK(simulation.physics_dt() == Catch::Approx(0.05 / 6.0));
  REQUIRE(changes.size() == 3);
  for (std::size_t index = 0; index < changes.size(); ++index) {
    CHECK(changes[index].time == Catch::Approx(0.125 + 0.05 * static_cast<double>(index)));
    CHECK(changes[index].acceleration == Catch::Approx(static_cast<double>(index + 1)));
  }
}

TEST_CASE("A reset drops the commands in flight", "[simulation]")
{
  sim::SimulationConfig config;
  config.control_period = 0.05;
  config.actuation_delay = 0.2;
  sim::ClosedLoopSimulation simulation{ config, sim::AckermannPlant{ {}, {} }, NumberingController{} };
  simulation.command_heading_speed({ .heading = 0.0, .speed = 5.0 });
  while (simulation.time() < 0.3 - 1e-9) { simulation.step(); }

  simulation.reset({});
  const auto changes = record_applied_changes(simulation, 1.0);

  REQUIRE_FALSE(changes.empty());
  CHECK(changes.front().time == Catch::Approx(0.2));
  for (const auto& change : changes) { CHECK(change.acceleration > 100.0); }
}

TEST_CASE("The physics step divides each delay into whole steps as well as the control period", "[simulation]")
{
  CHECK(sim::physics_step_for(0.05, 0.01, { 0.05 }) == Catch::Approx(0.01));
  CHECK(sim::physics_step_for(0.05, 0.01, { 0.125 }) == Catch::Approx(0.05 / 6.0));
  CHECK(sim::physics_step_for(0.05, 0.01, { 0.033 }) == Catch::Approx(0.001));
  CHECK(sim::physics_step_for(0.05, 0.01, { 0.02, 0.125 }) == Catch::Approx(0.005));
}

TEST_CASE("The physics step refuses a negative delay", "[simulation]")
{
  CHECK_THROWS_AS(sim::physics_step_for(0.05, 0.01, { -0.01 }), std::invalid_argument);
  CHECK_THROWS_AS(sim::physics_step_for(0.05, 0.01, { 0.0, -0.01 }), std::invalid_argument);
}

TEST_CASE("The physics step refuses a delay that no step of at least the shortest step divides", "[simulation]")
{
  CHECK_THROWS_AS(sim::physics_step_for(0.05, 0.01, { 0.00005 }), std::invalid_argument);
}

TEST_CASE("The controller reads the measurement of one sensing delay ago", "[simulation]")
{
  sim::SimulationConfig config;
  config.control_period = 0.05;
  config.sensing_delay = 0.02;
  sim::ClosedLoopSimulation simulation{ config, sim::AckermannPlant{ {}, {} }, PositionRecordingController{} };
  simulation.reset({ .speed = 5.0 });
  simulation.command_heading_speed({ .heading = 0.0, .speed = 5.0 });

  const auto true_positions = record_true_positions(simulation, 0.5);

  const auto& seen = simulation.controller().seen_x;
  REQUIRE(seen.size() == 10);
  for (std::size_t cycle = 1; cycle < seen.size(); ++cycle) {
    const double measured_at = 0.05 * static_cast<double>(cycle) - 0.02;
    CHECK(seen[cycle] == Catch::Approx(true_position_at(true_positions, measured_at)));
  }
}

TEST_CASE("Before one sensing delay has passed, the controller reads the first measurement", "[simulation]")
{
  sim::SimulationConfig config;
  config.control_period = 0.05;
  config.sensing_delay = 0.12;
  sim::ClosedLoopSimulation simulation{ config, sim::AckermannPlant{ {}, {} }, PositionRecordingController{} };
  simulation.reset({ .x = 3.0, .speed = 5.0 });
  simulation.command_heading_speed({ .heading = 0.0, .speed = 5.0 });

  const auto true_positions = record_true_positions(simulation, 0.2);

  const auto& seen = simulation.controller().seen_x;
  REQUIRE(seen.size() == 4);
  CHECK(seen[0] == Catch::Approx(3.0));
  CHECK(seen[1] == Catch::Approx(3.0));
  CHECK(seen[2] == Catch::Approx(3.0));
  CHECK(seen[3] == Catch::Approx(true_position_at(true_positions, 0.03)));
}

TEST_CASE("The simulation gives the controller the drive of each track of a plant that senses them", "[simulation]")
{
  sim::SimulationConfig config;
  config.noise.drive = 0.0;
  sim::ClosedLoopSimulation simulation{ config,
    sim::SkidSteerPlant{ {}, {} },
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
