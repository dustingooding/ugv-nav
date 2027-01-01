#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>
#include <vector>

#include "control/side_speed_drive.hpp"
#include "sim/ackermann_plant.hpp"
#include "sim/closed_loop_simulation.hpp"
#include "sim/skid_steer_plant.hpp"

namespace {
// Records each call. It shows that any TrackingController can be injected.
struct CountingController
{
  static constexpr auto turn_input = control::TurnInput::steering_angle;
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
struct TurningController
{
  static constexpr auto turn_input = control::TurnInput::steering_angle;

  auto compute(const control::ControlRequest&) -> control::ControllerOutput
  {
    return control::ControllerOutput{ .command = { .acceleration = 1.0, .turn = 0.5 } };
  }
  void reset() {}
  [[nodiscard]] auto horizon_steps() const -> int { return 5; }
  [[nodiscard]] auto step_dt() const -> double { return 0.1; }
};
static_assert(control::TrackingController<TurningController>);

// Keeps the last input of the control cycle, with all its readings.
struct InputRecordingEstimator
{
  std::optional<control::ControlCycleInput> last;

  void update(const control::ControlCycleInput& input, const control::ControlInput&) { last = input; }
  void reset() { last.reset(); }
  void set_braking_need(control::BrakingNeed) {}
  void forget_last_cycle() {}
  [[nodiscard]] auto estimate() const -> control::GroundEstimate { return {}; }
};
static_assert(control::LearnsGround<InputRecordingEstimator>);

// Issues an acceleration that names the command: 100 times the count of resets, plus the count of calls since the last
// reset. It shows when each command reaches the plant.
struct NumberingController
{
  static constexpr auto turn_input = control::TurnInput::steering_angle;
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
  static constexpr auto turn_input = control::TurnInput::steering_angle;
  std::vector<double> seen_x;

  auto compute(const control::ControlRequest& request) -> control::ControllerOutput
  {
    seen_x.push_back(request.estimate.state.x);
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
  static constexpr auto turn_input = control::TurnInput::steering_angle;
  std::vector<RequestTimes> requests;

  auto compute(const control::ControlRequest& request) -> control::ControllerOutput
  {
    requests.push_back({ .time = request.time, .measured_at = request.estimate.valid_at });
    return control::ControllerOutput{ .command = { .acceleration = 0.5, .turn = 0.0 } };
  }
  void reset() { requests.clear(); }
  [[nodiscard]] auto horizon_steps() const -> int { return 5; }
  [[nodiscard]] auto step_dt() const -> double { return 0.1; }
};
static_assert(control::TrackingController<TimeRecordingController>);

// Keeps the last request whole.
struct RequestRecordingController
{
  static constexpr auto turn_input = control::TurnInput::steering_angle;
  std::optional<control::ControlRequest> last;

  auto compute(const control::ControlRequest& request) -> control::ControllerOutput
  {
    last = request;
    return control::ControllerOutput{ .command = { .acceleration = 1.0, .turn = 0.2 } };
  }
  void reset() { last.reset(); }
  [[nodiscard]] auto horizon_steps() const -> int { return 5; }
  [[nodiscard]] auto step_dt() const -> double { return 0.1; }
};
static_assert(control::TrackingController<RequestRecordingController>);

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

TEST_CASE("The simulation gives the ground estimator the drive of each side of a plant that senses them", "[simulation]")
{
  sim::SimulationConfig config;
  config.noise.drive = 0.0;
  sim::ClosedLoopSimulation simulation{ config,
    sim::SkidSteerPlant{ {}, {} },
    TurningController{},
    InputRecordingEstimator{},
    control::SideSpeedDrive{ {} } };
  simulation.command_heading_speed({ .heading = 0.0, .speed = 2.0 });

  while (simulation.time() < 2.0 - 1e-9) { simulation.step(); }

  REQUIRE(simulation.ground_estimator().last.has_value());
  const auto& drive = simulation.ground_estimator().last->drive;
  REQUIRE(drive.has_value());
  REQUIRE(drive->sides.has_value());
  CHECK(drive->sides->left + drive->sides->right == Catch::Approx(drive->value).margin(1e-9));
  CHECK(drive->sides->right > drive->sides->left);
}

TEST_CASE("The estimate of the simulation states the measurement noise as its covariance", "[simulation][estimate]")
{
  sim::SimulationConfig config;
  config.noise = { .position = 0.1, .yaw = 0.02, .speed = 0.05 };
  sim::ClosedLoopSimulation simulation{ config, sim::AckermannPlant{ {}, {} }, RequestRecordingController{} };
  simulation.command_heading_speed({ .heading = 0.0, .speed = 5.0 });

  while (simulation.time() < 0.2 - 1e-9) { simulation.step(); }

  REQUIRE(simulation.controller().last.has_value());
  const auto& estimate = simulation.controller().last->estimate;
  CHECK(estimate.pose_covariance(0, 0) == Catch::Approx(0.01));
  CHECK(estimate.pose_covariance(1, 1) == Catch::Approx(0.01));
  CHECK(estimate.pose_covariance(2, 2) == Catch::Approx(0.0004));
  CHECK(estimate.speed_variance == Catch::Approx(0.0025));
  CHECK(estimate.position_source == control::PositionSource::ground_truth);
}

TEST_CASE("The estimate of the simulation gives the ground slope under the vehicle and its trend",
  "[simulation][estimate]")
{
  sim::SimulationConfig config;
  sim::AckermannPlant plant{ {}, {} };
  // A hill to the east: the climb along the heading steepens toward its flank.
  plant.set_terrain({ .grade_east = 0.05, .hills = { { .x = 15.0, .y = 0.0, .height = 2.0, .radius = 10.0 } } });
  const auto terrain = plant.terrain();
  sim::ClosedLoopSimulation simulation{ config, std::move(plant), RequestRecordingController{} };
  simulation.command_heading_speed({ .heading = 0.0, .speed = 5.0 });

  while (simulation.time() < 1.0 - 1e-9) { simulation.step(); }

  REQUIRE(simulation.controller().last.has_value());
  const auto& estimate = simulation.controller().last->estimate;
  REQUIRE(estimate.slope.has_value());
  const auto gradient = terrain.gradient(estimate.state.x, estimate.state.y);
  CHECK(estimate.slope->east == gradient.east);
  CHECK(estimate.slope->north == gradient.north);
  CHECK(estimate.slope->covariance.isZero());
  REQUIRE(estimate.slope_trend.has_value());
  CHECK(estimate.slope_trend->change_per_meter > 0.0);
  CHECK(estimate.slope_trend->standard_deviation == 0.0);
}

TEST_CASE("The simulation reports the estimate of the last control cycle", "[simulation][estimate]")
{
  sim::SimulationConfig config;
  config.sensing_delay = 0.02;
  sim::ClosedLoopSimulation simulation{ config, sim::AckermannPlant{ {}, {} }, RequestRecordingController{} };
  CHECK_FALSE(simulation.last_estimate().has_value());
  simulation.command_heading_speed({ .heading = 0.0, .speed = 5.0 });

  while (simulation.time() < 0.2 - 1e-9) { simulation.step(); }

  REQUIRE(simulation.last_estimate().has_value());
  CHECK(simulation.last_estimate()->valid_at == Catch::Approx(0.13));
  CHECK(simulation.controller().last->estimate.valid_at == Catch::Approx(0.13));
}

TEST_CASE("Each reading of the simulation states its standard deviation and the time it was read",
  "[simulation][estimate]")
{
  sim::SimulationConfig config;
  config.sensing_delay = 0.02;
  config.noise = { .acceleration = 0.03, .yaw_rate = 0.002, .wheel_speed = 0.04 };
  config.drive_sensor_tolerance = 0.1;
  sim::ClosedLoopSimulation simulation{ config, sim::AckermannPlant{ {}, {} }, TurningController{}, InputRecordingEstimator{} };
  simulation.command_heading_speed({ .heading = 0.0, .speed = 5.0 });

  while (simulation.time() < 0.2 - 1e-9) { simulation.step(); }

  REQUIRE(simulation.ground_estimator().last.has_value());
  const auto& request = *simulation.ground_estimator().last;
  REQUIRE(request.wheel_speed.has_value());
  CHECK(request.wheel_speed->standard_deviation == 0.04);
  CHECK(request.wheel_speed->measured_at == Catch::Approx(0.13));
  REQUIRE(request.turn.has_value());
  CHECK(request.turn->standard_deviation == 0.0);
  CHECK(request.turn->measured_at == Catch::Approx(0.13));
  REQUIRE(request.drive.has_value());
  CHECK(request.drive->tolerance == 0.1);
  CHECK(request.drive->measured_at == Catch::Approx(0.13));
  REQUIRE(request.imu.has_value());
  CHECK(request.imu->deviations.longitudinal_acceleration >= 0.03);
  CHECK(request.imu->deviations.lateral_acceleration >= 0.03);
  CHECK(request.imu->deviations.yaw_rate == 0.002);
  CHECK(request.imu->deviations.yaw_acceleration > 0.0);
  CHECK(request.imu->measured_at == Catch::Approx(0.13));
}

namespace {
// Sensors with a GNSS receiver that has no errors, its antenna 1 m ahead of base_link and 1 m up.
auto config_with_receiver(double latency) -> sim::SimulationConfig
{
  sim::SimulationConfig config;
  config.sensors.ground_truth = false;
  config.sensors.gnss.timing = { .rate = 10.0, .latency = latency };
  config.sensors.gnss.fix = control::GnssFix::rtk_fixed;
  config.gnss_antenna = control::pose_at(1.0, 0.0, 1.0);
  return config;
}
}// namespace

TEST_CASE("With a sensor set, the estimate is the newest fix of the receiver at base_link", "[simulation][estimate]")
{
  auto config = config_with_receiver(0.05);
  config.suspension = { .pitch_gradient = 0.0, .roll_gradient = 0.0 };
  sim::ClosedLoopSimulation simulation{ config, sim::AckermannPlant{ {}, {} }, RequestRecordingController{} };
  simulation.command_heading_speed({ .heading = 0.0, .speed = 5.0 });
  double true_x_at_fix = 0.0;
  while (simulation.time() < 1.0 - 1e-9) {
    if (std::abs(simulation.time() - 0.9) < 1e-9) { true_x_at_fix = simulation.plant().state().x; }
    simulation.step();
  }

  REQUIRE(simulation.controller().last.has_value());
  const auto& estimate = simulation.controller().last->estimate;
  CHECK(estimate.position_source == control::PositionSource::rtk_fixed);
  CHECK(estimate.valid_at == Catch::Approx(0.9));
  CHECK(estimate.state.x == Catch::Approx(true_x_at_fix).margin(1e-3));
}

TEST_CASE("On a slope, the antenna of the vehicle leans downhill", "[simulation][estimate]")
{
  constexpr double grade{ 0.1 };
  auto config = config_with_receiver(0.0);
  config.gnss_antenna = control::pose_at(0.0, 0.0, 2.0);
  sim::ClosedLoopSimulation simulation{
    config, sim::AckermannPlant{ {}, {}, control::Terrain{ .grade_east = grade } }, RequestRecordingController{}
  };

  simulation.step();

  // The latest-value adapter does not know the tilt, so the lean stays in its estimate.
  REQUIRE(simulation.controller().last.has_value());
  CHECK(simulation.controller().last->estimate.state.x == Catch::Approx(-2.0 * std::sin(std::atan(grade))).margin(1e-6));
}

namespace {
struct BrakingController
{
  static constexpr auto turn_input = control::TurnInput::steering_angle;
  std::optional<control::ControlRequest> last;

  auto compute(const control::ControlRequest& request) -> control::ControllerOutput
  {
    last = request;
    return control::ControllerOutput{ .command = { .acceleration = -5.0, .turn = 0.0 } };
  }
  void reset() { last.reset(); }
  [[nodiscard]] auto horizon_steps() const -> int { return 5; }
  [[nodiscard]] auto step_dt() const -> double { return 0.1; }
};
}// namespace

TEST_CASE("The brakes of a vehicle at rest do not turn the compass", "[simulation][estimate]")
{
  auto config = config_with_receiver(0.0);
  config.sensors.compass = { .timing = { .rate = 50.0 }, .drive_coupling = 0.1 };
  sim::ClosedLoopSimulation simulation{ config, sim::AckermannPlant{ {}, {} }, BrakingController{} };

  while (simulation.time() < 1.0 - 1e-9) { simulation.step(); }

  REQUIRE(simulation.plant().applied_drive() < -1.0);
  REQUIRE(simulation.controller().last.has_value());
  CHECK(simulation.controller().last->estimate.state.yaw == Catch::Approx(0.0).margin(1e-9));
}

namespace {
// Takes the command of the controller in reverse gear.
struct ReverseGearDrive
{
  using Command = control::DriveCommand;

  [[nodiscard]] auto command(const control::DriveRequest& request) const -> Command
  {
    return drive_command(request.output.command, control::TravelDirection::reverse);
  }
  void reset() {}
};
static_assert(control::DriveInterface<ReverseGearDrive>);
}// namespace

TEST_CASE("The motor of a vehicle that backs up turns the compass the other way", "[simulation][estimate][reverse]")
{
  auto config = config_with_receiver(0.0);
  config.sensors.compass = { .timing = { .rate = 50.0 }, .drive_coupling = 0.1 };
  sim::ClosedLoopSimulation simulation{ config,
    sim::AckermannPlant{ {}, {} },
    RequestRecordingController{},
    control::NoGroundEstimator{},
    ReverseGearDrive{} };

  while (simulation.time() < 1.0 - 1e-9) { simulation.step(); }

  REQUIRE(simulation.plant().applied_drive() < -0.5);
  REQUIRE(simulation.controller().last.has_value());
  const double compass_error = simulation.controller().last->estimate.state.yaw - simulation.plant().state().yaw;
  CHECK(compass_error < -0.01);
}

TEST_CASE("With a sensor set, the controller waits for the first fix", "[simulation][estimate]")
{
  sim::ClosedLoopSimulation simulation{
    config_with_receiver(0.2), sim::AckermannPlant{ {}, {} }, RequestRecordingController{}
  };
  simulation.command_heading_speed({ .heading = 0.0, .speed = 5.0 });

  while (simulation.time() < 0.15 - 1e-9) { simulation.step(); }
  CHECK_FALSE(simulation.controller().last.has_value());

  while (simulation.time() < 0.25 - 1e-9) { simulation.step(); }
  CHECK(simulation.controller().last.has_value());
}

namespace {
auto config_with_raw_imu() -> sim::SimulationConfig
{
  auto config = config_with_receiver(0.0);
  config.sensors.imu.timing = { .rate = 100.0 };
  config.imu_mount = control::pose_at(1.2, 0.0, 0.8);
  return config;
}
}// namespace

TEST_CASE("With a raw IMU, the controller reads the pull of the slope from the tilt", "[simulation][estimate][raw_imu]")
{
  sim::ClosedLoopSimulation simulation{ config_with_raw_imu(),
    sim::AckermannPlant{ {}, {}, control::Terrain{ .grade_east = 0.1 } },
    RequestRecordingController{} };

  while (simulation.time() < 0.5 - 1e-9) { simulation.step(); }

  REQUIRE(simulation.controller().last.has_value());
  REQUIRE(simulation.controller().last->imu.has_value());
  const auto& imu = *simulation.controller().last->imu;
  const auto truth = simulation.plant().imu();
  CHECK(imu.longitudinal_gravity == Catch::Approx(truth.longitudinal_gravity).margin(0.1));
  CHECK(imu.normal_gravity == Catch::Approx(truth.normal_gravity).margin(0.1));
}

TEST_CASE("With a raw IMU, driving on level ground reads only the tilt of the body as a slope",
  "[simulation][estimate][raw_imu]")
{
  // The recording controller commands 1 m/s² and a steady turn: the vehicle speeds up on a circle.
  sim::ClosedLoopSimulation simulation{ config_with_raw_imu(), sim::AckermannPlant{ {}, {} }, RequestRecordingController{} };

  double largest_along = 0.0;
  double largest_across = 0.0;
  while (simulation.time() < 6.0 - 1e-9) {
    simulation.step();
    if (const auto& request = simulation.controller().last; request and request->imu) {
      largest_along = std::max(largest_along, std::abs(request->imu->longitudinal_gravity));
      largest_across = std::max(largest_across, std::abs(request->imu->lateral_gravity));
    }
  }

  CHECK(simulation.plant().state().speed > 4.0);
  // The body pitches and rolls by its gradients times the acceleration (0.004 and 0.008 rad per m/s²), and the tilt
  // reads that as a slope: about 0.04 m/s² along at 1 m/s², and about 0.3 m/s² across at 4 m/s².
  CHECK(largest_along < 0.1);
  CHECK(largest_across < 0.4);
}

TEST_CASE("With a sensor set and no steering sensor, the ground estimator gets no turn", "[simulation][estimate]")
{
  auto config = config_with_receiver(0.0);
  config.sensors.steering.timing.rate = 0.0;
  sim::ClosedLoopSimulation simulation{ config, sim::AckermannPlant{ {}, {} }, TurningController{}, InputRecordingEstimator{} };

  while (simulation.time() < 0.5 - 1e-9) { simulation.step(); }

  REQUIRE(simulation.ground_estimator().last.has_value());
  CHECK_FALSE(simulation.ground_estimator().last->turn.has_value());
}

TEST_CASE("With a compass, the estimate's heading is the compass reading", "[simulation][estimate]")
{
  auto config = config_with_receiver(0.0);
  config.sensors.compass.timing = { .rate = 50.0 };
  config.sensors.compass.heading = { .bias = 0.1 };
  sim::ClosedLoopSimulation simulation{ config, sim::AckermannPlant{ {}, {} }, RequestRecordingController{} };

  while (simulation.time() < 0.5 - 1e-9) { simulation.step(); }

  REQUIRE(simulation.controller().last.has_value());
  const double error = simulation.controller().last->estimate.state.yaw - simulation.plant().state().yaw;
  // The bias of the compass, less the turn since the last reading.
  CHECK(std::abs(error) > 0.02);
  CHECK(std::abs(error) < 0.2);
}

TEST_CASE("The wheel speed of a sensor set states its scale error and the growth of the tire", "[simulation][estimate]")
{
  auto config = config_with_receiver(0.0);
  config.sensors.wheel_speed.timing = { .rate = 50.0 };
  config.sensors.wheel_speed.speed.scale = 0.02;
  config.sensors.wheel_speed.tire_growth = 0.001;
  sim::ClosedLoopSimulation simulation{ config, sim::AckermannPlant{ {}, {} }, TurningController{}, InputRecordingEstimator{} };

  while (simulation.time() < 5.0 - 1e-9) { simulation.step(); }

  REQUIRE(simulation.ground_estimator().last.has_value());
  const auto& wheel_speed = simulation.ground_estimator().last->wheel_speed;
  REQUIRE(wheel_speed.has_value());
  CHECK(wheel_speed->value > 3.0);
  CHECK(wheel_speed->scale_deviation
        == Catch::Approx(std::hypot(0.02, 0.001 * wheel_speed->value * wheel_speed->value)));
}

namespace {
// An IMU, a GNSS receiver and a compass: the parts of the state estimator.
auto config_with_estimator() -> sim::SimulationConfig
{
  auto config = config_with_raw_imu();
  config.full_drive = 5.0;
  config.sensors.imu.acceleration.white = 0.03;
  config.sensors.imu.angular_rate.white = 0.002;
  config.sensors.gnss.rtk_fixed = { .position = { .white = 0.01 }, .velocity = { .white = 0.03 } };
  config.sensors.compass.timing = { .rate = 50.0 };
  config.sensors.compass.heading = { .white = 0.005, .bias = 0.1 };
  return config;
}
}// namespace

TEST_CASE("With an IMU, a receiver and a compass, driving shows the bias of the compass", "[simulation][estimate]")
{
  sim::ClosedLoopSimulation simulation{
    config_with_estimator(), sim::AckermannPlant{ {}, {} }, RequestRecordingController{}
  };

  while (simulation.time() < 10.0 - 1e-9) { simulation.step(); }

  REQUIRE(simulation.controller().last.has_value());
  const auto& request = *simulation.controller().last;
  const auto& truth = simulation.plant().state();
  CHECK(truth.speed > 5.0);
  CHECK(std::abs(std::remainder(request.estimate.state.yaw - truth.yaw, 2.0 * std::numbers::pi)) < 0.04);
  CHECK(request.estimate.state.speed == Catch::Approx(truth.speed).margin(0.15));
  REQUIRE(request.imu.has_value());
  CHECK(request.imu->measured_at == Catch::Approx(request.estimate.valid_at));
}

TEST_CASE("With an IMU, a receiver and a compass, the slope of the ground comes from the sensors", "[simulation][estimate]")
{
  sim::ClosedLoopSimulation simulation{ config_with_estimator(),
    sim::AckermannPlant{ {}, {}, control::Terrain{ .grade_east = 0.05, .grade_north = -0.03 } },
    RequestRecordingController{} };

  while (simulation.time() < 10.0 - 1e-9) { simulation.step(); }

  REQUIRE(simulation.controller().last.has_value());
  const auto& slope = simulation.controller().last->estimate.slope;
  REQUIRE(slope.has_value());
  CHECK(slope->east != 0.05);
  CHECK(slope->east == Catch::Approx(0.05).margin(0.02));
  CHECK(slope->north == Catch::Approx(-0.03).margin(0.02));
  CHECK(slope->covariance.trace() > 0.0);
}

TEST_CASE("The brakes hold the vehicle on a slope until the state estimator starts", "[simulation][estimate]")
{
  sim::ClosedLoopSimulation simulation{ config_with_estimator(),
    sim::AckermannPlant{ {}, {}, control::Terrain{ .grade_east = -0.15 } },
    RequestRecordingController{} };

  while (simulation.time() < 1.0 - 1e-9) { simulation.step(); }
  CHECK_FALSE(simulation.controller().last.has_value());
  CHECK(simulation.plant().state().speed == Catch::Approx(0.0).margin(1e-6));

  while (simulation.time() < 3.0 - 1e-9) { simulation.step(); }
  CHECK(simulation.controller().last.has_value());
  CHECK(simulation.plant().state().speed > 0.5);
}

TEST_CASE("The sides hold a skid-steer on a slope until the state estimator starts", "[simulation][estimate]")
{
  sim::ClosedLoopSimulation simulation{ config_with_estimator(),
    sim::SkidSteerPlant{ {}, {}, control::Terrain{ .grade_east = -0.15 } },
    RequestRecordingController{},
    control::NoGroundEstimator{},
    control::SideSpeedDrive{ {} } };

  while (simulation.time() < 1.0 - 1e-9) { simulation.step(); }
  CHECK(simulation.drive_command().acceleration == 0.0);
  CHECK(simulation.plant().state().speed == Catch::Approx(0.0).margin(0.01));

  while (simulation.time() < 3.0 - 1e-9) { simulation.step(); }
  CHECK(simulation.controller().last.has_value());
}

TEST_CASE("A reset starts the state estimator again", "[simulation][estimate]")
{
  sim::ClosedLoopSimulation simulation{
    config_with_estimator(), sim::AckermannPlant{ {}, {} }, RequestRecordingController{}
  };
  while (simulation.time() < 4.0 - 1e-9) { simulation.step(); }

  simulation.reset({ .x = 20.0, .y = -5.0 });
  while (simulation.time() < 1.0 - 1e-9) { simulation.step(); }
  CHECK_FALSE(simulation.controller().last.has_value());

  while (simulation.time() < 2.0 - 1e-9) { simulation.step(); }
  REQUIRE(simulation.controller().last.has_value());
  CHECK(simulation.controller().last->estimate.state.x == Catch::Approx(simulation.plant().state().x).margin(0.1));
  CHECK(simulation.controller().last->estimate.state.y == Catch::Approx(-5.0).margin(0.2));
}

TEST_CASE("With a motor-speed sensor, the ground estimator gets no wheel speed below its least speed", "[simulation][estimate]")
{
  auto config = config_with_receiver(0.0);
  config.sensors.wheel_speed.timing = { .rate = 50.0 };
  config.sensors.wheel_speed.min_speed = 100.0;
  sim::ClosedLoopSimulation simulation{ config, sim::AckermannPlant{ {}, {} }, TurningController{}, InputRecordingEstimator{} };

  while (simulation.time() < 2.0 - 1e-9) { simulation.step(); }

  REQUIRE(simulation.ground_estimator().last.has_value());
  CHECK(simulation.plant().state().speed > 1.0);
  CHECK_FALSE(simulation.ground_estimator().last->wheel_speed.has_value());
}
