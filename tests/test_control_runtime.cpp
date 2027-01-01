#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

#include "control/ackermann_model.hpp"
#include "control/control_runtime.hpp"
#include "control/motion_model.hpp"
#include "control/mpc_controller.hpp"
#include "control/side_speed_drive.hpp"
#include "control/terrain_aware_model.hpp"

using Catch::Approx;

namespace {

struct GroundModel
{
  control::Terrain terrain{};
  control::GradeTrend grade_trend{};
};

// Keeps each request and the ground that its model had for it, and issues an acceleration that counts the requests.
struct RecordingController
{
  static constexpr auto turn_input = control::TurnInput::steering_angle;
  std::vector<control::ControlRequest> requests;
  std::vector<control::Terrain> terrains;
  control::QpStatus status{ control::QpStatus::solved };
  std::optional<merit::Result> check{};
  int resets{ 0 };
  GroundModel ground{};

  auto compute(const control::ControlRequest& request) -> control::ControllerOutput
  {
    requests.push_back(request);
    terrains.push_back(ground.terrain);
    control::ControllerOutput output{ .command = { .acceleration = static_cast<double>(requests.size()), .turn = 0.1 } };
    output.diagnostics.status = status;
    output.diagnostics.check = check;
    return output;
  }
  void reset() { ++resets; }
  [[nodiscard]] auto horizon_steps() const -> int { return 5; }
  [[nodiscard]] auto step_dt() const -> double { return 0.1; }
  [[nodiscard]] auto model() const -> const GroundModel& { return ground; }
  void set_model(const GroundModel& model) { ground = model; }
};
static_assert(control::TrackingController<RecordingController>);

// Gives a grip of 100 m/s² times one more than the count of its updates, and keeps what each update got.
struct CountingGroundEstimator
{
  std::vector<control::ControlCycleInput> inputs{};
  std::vector<control::ControlInput> commands{};
  std::vector<control::Terrain> terrains{};
  int resets{ 0 };
  int forgotten{ 0 };
  control::BrakingNeed braking{ control::BrakingNeed::planned };
  GroundModel ground{};
  std::optional<double> measured_grip{};// the grip after an update, in place of the count
  control::GroundReadings next_readings{};// what the next update measures
  control::GroundReadings readings{};

  void update(const control::ControlCycleInput& input, const control::ControlInput& command)
  {
    inputs.push_back(input);
    commands.push_back(command);
    terrains.push_back(ground.terrain);
    readings = next_readings;
  }
  void reset()
  {
    readings = {};
    ++resets;
  }
  void forget_last_cycle() { ++forgotten; }
  void set_braking_need(control::BrakingNeed need) { braking = need; }
  [[nodiscard]] auto estimate() const -> control::GroundEstimate
  {
    const double count = 1.0 + static_cast<double>(inputs.size());
    return { .grip = measured_grip and not inputs.empty() ? *measured_grip : 100.0 * count, .readings = readings };
  }
  [[nodiscard]] auto model() const -> const GroundModel& { return ground; }
  void set_model(const GroundModel& model) { ground = model; }
};
static_assert(control::LearnsGround<CountingGroundEstimator>);

using RecordingRuntime = control::ControlRuntime<RecordingController, CountingGroundEstimator>;

auto runtime_with(RecordingController controller = {}) -> RecordingRuntime
{
  RecordingRuntime runtime{ control::GuidanceParams{}, std::move(controller) };
  runtime.guidance().command_heading_speed({ .heading = 0.0, .speed = 5.0 });
  return runtime;
}

auto cycle_at(double time, control::VehicleState state = {}) -> control::ControlCycleInput
{
  return { .time = time, .elapsed = 0.05, .estimate = control::exact_estimate(state, time) };
}

}// namespace

TEST_CASE("Control runtime: a cycle gives the command of the drive for the controller's output", "[control_runtime]")
{
  auto runtime = runtime_with();

  const auto command = runtime.cycle(cycle_at(0.0));

  REQUIRE(command.has_value());
  CHECK(command->acceleration == 1.0);
  CHECK(command->turn == 0.1);
  CHECK(runtime.command().acceleration == 1.0);
}

TEST_CASE("Control runtime: the drive gets the measured state, the period and the step of the plan", "[control_runtime]")
{
  control::ControlRuntime runtime{
    control::GuidanceParams{},
    RecordingController{},
    control::NoGroundEstimator{},
    control::SideSpeedDrive{ { .slip_lead = 1.0 } }
  };
  runtime.guidance().command_heading_speed({ .heading = 0.0, .speed = 5.0 });

  const auto command = runtime.cycle(cycle_at(0.0, { .speed = 2.0 }));

  REQUIRE(command.has_value());
  CHECK(command->speed > 1.0);
  CHECK(command->speed < 3.0 + 1e-9);
}

TEST_CASE("Control runtime: the ground estimator and the controller get the times and the readings of the cycle", "[control_runtime]")
{
  auto runtime = runtime_with();
  auto input = cycle_at(2.0, { .x = 3.0, .speed = 4.0 });
  input.estimate.valid_at = 1.9;
  input.elapsed = 0.02;
  input.imu = control::ImuReading{ .longitudinal_acceleration = 0.7 };
  input.turn = control::Reading{ .value = 0.2 };
  input.wheel_speed = control::Reading{ .value = 4.1 };
  input.drive = control::DriveMeasurement{ .value = 0.9, .tolerance = 0.05 };

  REQUIRE(runtime.cycle(input).has_value());

  const auto& request = runtime.controller().requests.back();
  CHECK(request.time == 2.0);
  CHECK(request.elapsed == 0.02);
  CHECK(request.estimate.valid_at == 1.9);
  CHECK(request.estimate.state.x == 3.0);
  CHECK(request.imu->longitudinal_acceleration == 0.7);
  CHECK(request.reference.points.size() == 6);
  const auto& read = runtime.ground_estimator().inputs.back();
  CHECK(read.elapsed == 0.02);
  CHECK(read.estimate.valid_at == 1.9);
  CHECK(read.imu->longitudinal_acceleration == 0.7);
  CHECK(read.turn->value == 0.2);
  CHECK(read.wheel_speed->value == 4.1);
  CHECK(read.drive->value == 0.9);
}

TEST_CASE("Control runtime: the controller gets the command of the cycle before", "[control_runtime]")
{
  auto runtime = runtime_with();

  REQUIRE(runtime.cycle(cycle_at(0.0)).has_value());
  REQUIRE(runtime.cycle(cycle_at(0.05)).has_value());

  CHECK(runtime.controller().requests[0].previous_command.acceleration == 0.0);
  CHECK(runtime.controller().requests[1].previous_command.acceleration == 1.0);
}

TEST_CASE("Control runtime: before the first estimate, a cycle gives no command and says so", "[control_runtime]")
{
  auto runtime = runtime_with();

  const auto command = runtime.cycle({ .time = 0.05, .elapsed = 0.05, .estimate = {} });

  REQUIRE_FALSE(command.has_value());
  CHECK(command.error() == control::NoCommand::position_invalid);
  CHECK(runtime.controller().requests.empty());
}

TEST_CASE("Control runtime: the ground estimator knows of an urgent stop, but not of a comfortable one",
  "[control_runtime]")
{
  auto runtime = runtime_with();
  (void)runtime.cycle(cycle_at(0.0, { .speed = 5.0 }));
  CHECK(runtime.ground_estimator().braking != control::BrakingNeed::urgent);

  runtime.guidance().set_gear(control::Gear::park);
  (void)runtime.cycle(cycle_at(0.05, { .speed = 5.0 }));
  (void)runtime.cycle(cycle_at(0.10, { .speed = 5.0 }));
  CHECK(runtime.ground_estimator().braking != control::BrakingNeed::urgent);

  runtime.guidance().emergency_stop();
  (void)runtime.cycle(cycle_at(0.15, { .speed = 5.0 }));
  (void)runtime.cycle(cycle_at(0.20, { .speed = 5.0 }));
  CHECK(runtime.ground_estimator().braking == control::BrakingNeed::urgent);
}

TEST_CASE("Control runtime: the ground estimator knows when the vehicle outruns its plan", "[control_runtime]")
{
  auto runtime = runtime_with();
  runtime.guidance().set_gear(control::Gear::park);
  (void)runtime.cycle(cycle_at(0.0, { .speed = 0.0 }));
  (void)runtime.cycle(cycle_at(0.05, { .speed = 0.0 }));
  CHECK(runtime.ground_estimator().braking == control::BrakingNeed::planned);

  (void)runtime.cycle(cycle_at(0.10, { .speed = 1.0 }));

  CHECK(runtime.ground_estimator().braking == control::BrakingNeed::more);
}

TEST_CASE("Control runtime: a lost speed or heading engages the emergency stop on the state carried on",
  "[control_runtime][estimate_lost]")
{
  for (const auto lost : { &control::EstimateStatuses::speed, &control::EstimateStatuses::heading }) {
    auto runtime = runtime_with();
    REQUIRE(runtime.cycle(cycle_at(0.0, { .x = 10.0, .speed = 4.0 })).has_value());
    auto input = cycle_at(0.05, { .x = 500.0, .speed = 90.0 });
    input.estimate.status.*lost = control::EstimateStatus::invalid;

    REQUIRE(runtime.cycle(input).has_value());

    const auto& status = std::as_const(runtime).guidance().status();
    CHECK(status.emergency_stopped);
    CHECK(status.emergency_stop_cause == control::EmergencyStopCause::state_lost);
    CHECK(runtime.controller().requests.back().estimate.state.x == Approx(10.2));
    CHECK(runtime.controller().requests.back().estimate.state.speed == Approx(4.0));
  }
}

TEST_CASE("Control runtime: after a lost speed, the estimate counts again only from the release of the emergency stop",
  "[control_runtime][estimate_lost]")
{
  auto runtime = runtime_with();
  REQUIRE(runtime.cycle(cycle_at(0.0, { .x = 10.0, .speed = 4.0 })).has_value());
  auto lost = cycle_at(0.05);
  lost.estimate.status.speed = control::EstimateStatus::invalid;
  REQUIRE(runtime.cycle(lost).has_value());
  const auto updates = runtime.ground_estimator().inputs.size();

  REQUIRE(runtime.cycle(cycle_at(0.1, { .x = 50.0, .speed = 0.0 })).has_value());
  CHECK(runtime.controller().requests.back().estimate.state.x < 11.0);
  CHECK(runtime.ground_estimator().inputs.size() == updates);
  CHECK(runtime.ground_estimator().forgotten == 2);

  runtime.guidance().release_emergency_stop();
  REQUIRE(runtime.cycle(cycle_at(0.15, { .x = 50.0, .speed = 0.0 })).has_value());
  CHECK(runtime.controller().requests.back().estimate.state.x == 50.0);
  CHECK_FALSE(std::as_const(runtime).guidance().status().emergency_stopped);
}

TEST_CASE("Control runtime: an estimate whose time stands still engages the emergency stop after the timeout",
  "[control_runtime][estimate_lost]")
{
  auto runtime = runtime_with();
  const auto frozen = cycle_at(0.0, { .speed = 4.0 });
  const auto stopped_at = [&](double time) {
    auto input = frozen;
    input.time = time;
    REQUIRE(runtime.cycle(input).has_value());
    return std::as_const(runtime).guidance().status().emergency_stopped;
  };

  CHECK_FALSE(stopped_at(0.0));
  CHECK_FALSE(stopped_at(0.25));
  CHECK(stopped_at(0.35));
}

TEST_CASE("Control runtime: an estimator that starts again on purpose is no loss", "[control_runtime][estimate_lost]")
{
  auto runtime = runtime_with();
  REQUIRE(runtime.cycle(cycle_at(0.0, { .speed = 4.0 })).has_value());
  runtime.restart_estimate();

  CHECK_FALSE(runtime.cycle({ .time = 0.05, .elapsed = 0.05, .estimate = {} }).has_value());
  CHECK(runtime.cycle(cycle_at(3.0)).has_value());
  CHECK_FALSE(std::as_const(runtime).guidance().status().emergency_stopped);
}

TEST_CASE("Control runtime: without a position, the vehicle stops in comfort and goes on when it is back",
  "[control_runtime][estimate_lost]")
{
  auto runtime = runtime_with();
  REQUIRE(runtime.cycle(cycle_at(0.0, { .x = 10.0, .speed = 4.0 })).has_value());
  auto input = cycle_at(0.05, { .x = 0.0, .speed = 3.9 });
  input.estimate.status.position = control::EstimateStatus::invalid;

  REQUIRE(runtime.cycle(input).has_value());

  const auto& status = std::as_const(runtime).guidance().status();
  REQUIRE(std::holds_alternative<control::Stopping>(status.motion));
  CHECK(std::get<control::Stopping>(status.motion).stop.cause == control::StopCause::position_lost);
  CHECK(runtime.controller().requests.back().estimate.state.x == Approx(10.2));
  CHECK(runtime.controller().requests.back().estimate.state.speed == Approx(3.9));

  REQUIRE(runtime.cycle(cycle_at(0.1, { .x = 10.4, .speed = 3.8 })).has_value());
  CHECK(std::holds_alternative<control::Driving>(status.motion));
}

TEST_CASE("Control runtime: an estimate with no heading or no speed gives no command and says so", "[control_runtime]")
{
  auto runtime = runtime_with();
  auto no_heading = cycle_at(0.0);
  no_heading.estimate.status.heading = control::EstimateStatus::invalid;
  auto no_speed = cycle_at(0.0);
  no_speed.estimate.status.speed = control::EstimateStatus::invalid;

  const auto without_heading = runtime.cycle(no_heading);
  const auto without_speed = runtime.cycle(no_speed);

  REQUIRE_FALSE(without_heading.has_value());
  CHECK(without_heading.error() == control::NoCommand::heading_invalid);
  REQUIRE_FALSE(without_speed.has_value());
  CHECK(without_speed.error() == control::NoCommand::speed_invalid);
  CHECK(runtime.controller().requests.empty());
}

TEST_CASE("Control runtime: a speed, heading or time that is not a number counts as lost", "[control_runtime][non_finite]")
{
  const double not_a_number = std::numeric_limits<double>::quiet_NaN();
  auto no_speed = cycle_at(0.05, { .x = 500.0, .speed = not_a_number });
  auto no_heading = cycle_at(0.05, { .x = 500.0, .yaw = not_a_number, .speed = 90.0 });
  auto no_time = cycle_at(0.05, { .x = 500.0, .speed = 90.0 });
  no_time.estimate.valid_at = not_a_number;

  for (const auto& input : { no_speed, no_heading, no_time }) {
    auto runtime = runtime_with();
    REQUIRE(runtime.cycle(cycle_at(0.0, { .x = 10.0, .speed = 4.0 })).has_value());

    REQUIRE(runtime.cycle(input).has_value());

    const auto& status = std::as_const(runtime).guidance().status();
    CHECK(status.emergency_stop_cause == control::EmergencyStopCause::state_lost);
    CHECK(runtime.controller().requests.back().estimate.state.x == Approx(10.2));
    CHECK(runtime.controller().requests.back().estimate.state.speed == Approx(4.0));
  }
}

TEST_CASE("Control runtime: a position that is not a number counts as lost", "[control_runtime][non_finite]")
{
  const double not_a_number = std::numeric_limits<double>::quiet_NaN();
  auto no_position = cycle_at(0.05, { .y = not_a_number, .speed = 3.9 });
  auto no_frame = cycle_at(0.05, { .x = 500.0, .speed = 3.9 });
  no_frame.estimate.odom_to_map.rotation = not_a_number;
  auto no_covariance = cycle_at(0.05, { .x = 500.0, .speed = 3.9 });
  no_covariance.estimate.pose_covariance(0, 0) = not_a_number;

  for (const auto& input : { no_position, no_frame, no_covariance }) {
    auto runtime = runtime_with();
    REQUIRE(runtime.cycle(cycle_at(0.0, { .x = 10.0, .speed = 4.0 })).has_value());

    REQUIRE(runtime.cycle(input).has_value());

    const auto& status = std::as_const(runtime).guidance().status();
    REQUIRE(std::holds_alternative<control::Stopping>(status.motion));
    CHECK(std::get<control::Stopping>(status.motion).stop.cause == control::StopCause::position_lost);
    CHECK(runtime.controller().requests.back().estimate.state.x == Approx(10.2));
    CHECK(runtime.controller().requests.back().estimate.state.y == Approx(0.0));
  }
}

TEST_CASE("Control runtime: a clock that is not a number, or that goes back, engages the emergency stop",
  "[control_runtime][non_finite]")
{
  for (const double time : { std::numeric_limits<double>::quiet_NaN(), 0.9 }) {
    auto runtime = runtime_with();
    REQUIRE(runtime.cycle(cycle_at(1.0, { .speed = 4.0 })).has_value());
    auto input = cycle_at(1.05, { .speed = 4.0 });
    input.time = time;

    REQUIRE(runtime.cycle(input).has_value());

    const auto& status = std::as_const(runtime).guidance().status();
    CHECK(status.emergency_stop_cause == control::EmergencyStopCause::state_lost);
  }
}

TEST_CASE("Control runtime: a first estimate that is not a number gives no command", "[control_runtime][non_finite]")
{
  auto runtime = runtime_with();

  const auto command = runtime.cycle(cycle_at(0.0, { .x = std::numeric_limits<double>::quiet_NaN() }));

  REQUIRE_FALSE(command.has_value());
  CHECK(command.error() == control::NoCommand::position_invalid);
  CHECK(runtime.controller().requests.empty());
}

TEST_CASE("Control runtime: the controller predicts on the slope of the estimate", "[control_runtime]")
{
  auto runtime = runtime_with();
  auto input = cycle_at(0.0);
  input.estimate.slope = control::GroundSlope{ .east = 0.08, .north = 0.03 };

  REQUIRE(runtime.cycle(input).has_value());

  CHECK(runtime.controller().terrains.back().grade_east == 0.08);
  CHECK(runtime.controller().terrains.back().grade_north == 0.03);
}

TEST_CASE("Control runtime: a controller that does not predict terrain gets level ground", "[control_runtime]")
{
  auto runtime = runtime_with();
  runtime.set_local_ground({ .terrain_aware = false });
  auto input = cycle_at(0.0);
  input.estimate.slope = control::GroundSlope{ .east = 0.08 };

  REQUIRE(runtime.cycle(input).has_value());

  CHECK(runtime.controller().terrains.back() == control::Terrain{});
}

TEST_CASE("Control runtime: the ground estimator predicts on the slope of the estimate", "[control_runtime]")
{
  auto runtime = runtime_with();
  auto input = cycle_at(0.0);
  input.estimate.slope = control::GroundSlope{ .east = 0.08, .north = 0.03 };

  REQUIRE(runtime.cycle(input).has_value());

  CHECK(runtime.ground_estimator().terrains.back().grade_east == 0.08);
  CHECK(runtime.ground_estimator().terrains.back().grade_north == 0.03);
}

TEST_CASE("Control runtime: the ground estimator gets the command of the cycle before", "[control_runtime]")
{
  auto runtime = runtime_with();

  REQUIRE(runtime.cycle(cycle_at(0.0)).has_value());
  REQUIRE(runtime.cycle(cycle_at(0.05)).has_value());

  CHECK(runtime.ground_estimator().commands[0].acceleration == 0.0);
  CHECK(runtime.ground_estimator().commands[1].acceleration == 1.0);
}

TEST_CASE("Control runtime: the controller plans with the ground of the same cycle, which the runtime reports",
  "[control_runtime]")
{
  auto runtime = runtime_with();

  REQUIRE(runtime.cycle(cycle_at(0.0)).has_value());

  CHECK(runtime.controller().requests.back().ground.grip == 200.0);
  CHECK(runtime.ground().grip == 200.0);
}

TEST_CASE("Control runtime: the guidance plans within the grip that the same cycle measured", "[control_runtime]")
{
  // On ice, the reference of a stop brakes no harder than the grip. The first cycle already measures the ice.
  auto runtime = runtime_with();
  runtime.guidance().set_speed_profile(
    { .cruise_speed = 8.0,
      .ground = control::GroundCapability{
        .body = { .rolling_resistance = 0.0, .drag_area = 0.0, .traction_coefficient = 0.9 } } });
  runtime.guidance().emergency_stop();
  runtime.ground_estimator().measured_grip = 1.0;

  REQUIRE(runtime.cycle(cycle_at(0.0, { .speed = 6.0 })).has_value());

  const auto& points = runtime.reference().points;
  REQUIRE(points.size() > 2);
  const double braking = (points[0].speed - points[1].speed) / 0.1;
  CHECK(braking > 0.0);
  CHECK(braking <= 1.0 + 1e-6);
}

TEST_CASE("Control runtime: a vehicle that learns nothing of the ground reports no grip and no resistance",
  "[control_runtime]")
{
  const control::ControlRuntime runtime{ control::GuidanceParams{}, RecordingController{} };

  CHECK_FALSE(runtime.ground().grip.has_value());
  CHECK(runtime.ground().resistance == 0.0);
}

namespace {
constexpr control::GroundRecorderParams recorder_params{
  .stretch = 0.5, .position_tolerance = 0.05, .nominal_grip = 8.0, .rolling_load = 0.15, .jump = 5.0
};

const control::GroundReadings slide_reading{ .grip = control::GripReading{ .value = 2.0, .tolerance = 0.1, .least = false } };

// One cycle at `x`, whose estimator gives `readings`.
void measure_ground_at(RecordingRuntime& runtime, double x, const control::GroundReadings& readings)
{
  runtime.ground_estimator().next_readings = readings;
  REQUIRE(runtime.cycle(cycle_at(0.0, { .x = x, .speed = 2.0 })).has_value());
}

// Drives one stretch from `start` with a grip reading at its start, and gives the number of the stretch.
auto stretch_number_after_driving_from(RecordingRuntime& runtime, double start) -> std::uint64_t
{
  measure_ground_at(runtime, start, slide_reading);
  measure_ground_at(runtime, start + 0.6, {});
  const auto readings = runtime.take_ground_readings();
  REQUIRE(readings.size() == 1);
  return readings.front().sequence;
}
}// namespace

TEST_CASE("Control runtime: without a ground recorder it gives no ground readings", "[control_runtime][ground_readings]")
{
  auto runtime = runtime_with();

  measure_ground_at(runtime, 0.0, slide_reading);
  measure_ground_at(runtime, 1.0, slide_reading);
  measure_ground_at(runtime, 1.2, slide_reading);

  CHECK(runtime.take_ground_readings().empty());
}

TEST_CASE("Control runtime: it records the readings of the ground at the pose of the cycle that measured them",
  "[control_runtime][ground_readings]")
{
  auto runtime = runtime_with();
  runtime.set_ground_recorder(recorder_params);

  measure_ground_at(runtime, 0.0, {});
  measure_ground_at(runtime, 0.2, slide_reading);
  measure_ground_at(runtime, 0.4, {});
  measure_ground_at(runtime, 0.6, {});

  const auto readings = runtime.take_ground_readings();
  REQUIRE(readings.size() == 1);
  CHECK(readings[0].value == Approx(0.25));
  CHECK(readings[0].pose.x == Approx(0.2));
  CHECK(runtime.take_ground_readings().empty());
}

TEST_CASE("Control runtime: a ground reading is on the local map in the cycle that ends its stretch, and stays there",
  "[control_runtime][ground_readings][local_map]")
{
  auto runtime = runtime_with();
  runtime.set_ground_recorder(recorder_params);
  control::GroundSensing sensing;
  sensing.sensor.set_source("terrain", control::terrain_source({}, 1.0));
  sensing.sensor.set_source("surface", control::surface_source({}, 0.7));
  runtime.set_local_map(control::LocalMap{ sensing,
    { .ground = control::GroundCapability{ .terrain = {}, .body = {}, .limits = {} } },
    {},
    {},
    {} });
  const auto cost = [&] { return runtime.guidance().local_costmap()->at(0.2, 0.1)->value; };
  measure_ground_at(runtime, 0.0, {});
  const double before = cost();

  measure_ground_at(runtime, 0.2, slide_reading);
  measure_ground_at(runtime, 0.8, {});

  const double learned = cost();
  CHECK(learned > before + 10.0);
  CHECK(runtime.take_ground_readings().size() == 1);
  runtime.follow_waypoints({ { 0.0, 0.0 }, { 50.0, 0.0 } }, control::PathClosure::open, {});
  runtime.reset();
  CHECK(cost() == Approx(learned));
}

namespace {
// The speed that a runtime plans on a turn 20 m ahead of a vehicle that senses ground of `grip` around it.
auto planned_speed_at_turn(double grip, const control::FrameTransform& odom_to_map) -> double
{
  auto runtime = runtime_with();
  const control::SpeedProfileParams vehicle{ .cruise_speed = 8.0,
    .max_lateral_acceleration = 4.0,
    .ground = control::GroundCapability{ .terrain = {}, .body = {}, .limits = {} } };
  control::GroundSensing sensing;
  sensing.sensor.set_source("surface",
    [=](double x, double y) {
      // Slick only around the turn, which is at (20, 0) in `map`.
      const auto place = odom_to_map.apply({ x, y });
      return control::surface_source({ .grip = place.x() > 10.0 ? grip : 1.0 }, 0.7)(x, y);
    });
  runtime.set_local_map(control::LocalMap{ sensing, vehicle, {}, {}, {} });
  runtime.follow_waypoints({ { 0.0, 0.0 }, { 20.0, 0.0 }, { 20.0, 20.0 } }, control::PathClosure::open, vehicle);
  auto input = cycle_at(0.0, { .x = 19.0, .speed = 8.0 });
  input.estimate.odom_to_map = odom_to_map;
  (void)runtime.cycle(input);
  return runtime.reference().points.front().speed;
}
}// namespace

TEST_CASE("Control runtime: the vehicle plans a turn on the ground that it senses, wherever odom lies in map",
  "[control_runtime][local_map][found_ground]")
{
  const double dry = planned_speed_at_turn(1.0, {});
  const double iced = planned_speed_at_turn(0.1, {});

  CHECK(iced < 0.8 * dry);
  CHECK(planned_speed_at_turn(0.1, { .translation = { 300.0, -40.0 }, .rotation = 0.5 }) == Approx(iced).epsilon(0.05));
}

TEST_CASE("Control runtime: a new route, appended waypoints and a reset each start a new pass of ground readings",
  "[control_runtime][ground_readings]")
{
  auto runtime = runtime_with();
  runtime.set_ground_recorder(recorder_params);
  const std::vector<control::Waypoint> route{ { 0.0, 0.0 }, { 50.0, 0.0 } };

  const auto first = stretch_number_after_driving_from(runtime, 0.0);
  runtime.follow_waypoints(route, control::PathClosure::open, {});
  const auto after_route = stretch_number_after_driving_from(runtime, 1.0);
  runtime.append_waypoints({ { 60.0, 0.0 } });
  const auto after_append = stretch_number_after_driving_from(runtime, 2.0);
  runtime.reset();
  const auto after_reset = stretch_number_after_driving_from(runtime, 3.0);

  CHECK(after_route > first + 1);
  CHECK(after_append > after_route + 1);
  CHECK(after_reset > after_append + 1);
}

TEST_CASE("Control runtime: a step of the position starts a new pass of ground readings",
  "[control_runtime][ground_readings]")
{
  auto runtime = runtime_with();
  runtime.set_ground_recorder(recorder_params);
  const auto first = stretch_number_after_driving_from(runtime, 0.0);
  const auto second = stretch_number_after_driving_from(runtime, 0.6);
  auto corrected = cycle_at(0.0, { .x = 1.4, .speed = 2.0 });
  corrected.estimate.odom_to_map.translation = { 0.2, 0.0 };
  runtime.ground_estimator().next_readings = slide_reading;
  REQUIRE(runtime.cycle(corrected).has_value());
  corrected.estimate.state.x = 2.0;
  REQUIRE(runtime.cycle(corrected).has_value());

  const auto readings = runtime.take_ground_readings();

  CHECK(second == first + 1);
  REQUIRE(readings.size() == 1);
  CHECK(readings.front().sequence > second + 1);
}

TEST_CASE("Control runtime: appended waypoints keep the controller's plan and the learned ground", "[control_runtime]")
{
  auto runtime = runtime_with();
  runtime.follow_waypoints({ { 0.0, 0.0 }, { 50.0, 0.0 } }, control::PathClosure::open, {});
  const int controller_resets = runtime.controller().resets;
  const int ground_resets = runtime.ground_estimator().resets;

  runtime.append_waypoints({ { 60.0, 0.0 } });

  CHECK(runtime.controller().resets == controller_resets);
  CHECK(runtime.ground_estimator().resets == ground_resets);
  CHECK(std::as_const(runtime).guidance().mission()->course().waypoints().back().x == 60.0);
}

TEST_CASE("Control runtime: solves that keep failing engage the emergency stop", "[control_runtime]")
{
  auto runtime = runtime_with({ .status = control::QpStatus::failed });

  for (int cycle = 0; cycle <= 12; ++cycle) { REQUIRE(runtime.cycle(cycle_at(0.05 * cycle)).has_value()); }

  const auto& status = std::as_const(runtime).guidance().status();
  CHECK(status.emergency_stopped);
  CHECK(status.emergency_stop_cause == control::EmergencyStopCause::solver_failures);
}

TEST_CASE("Control runtime: rejected solutions of the solver engage the emergency stop", "[control_runtime]")
{
  auto runtime = runtime_with(
    { .status = control::QpStatus::solved, .check = merit::Result{ .status = merit::Status::out_of_tolerance, .finding = {} } });

  for (int cycle = 0; cycle <= 12; ++cycle) { REQUIRE(runtime.cycle(cycle_at(0.05 * cycle)).has_value()); }

  const auto& status = std::as_const(runtime).guidance().status();
  CHECK(status.emergency_stopped);
  CHECK(status.emergency_stop_cause == control::EmergencyStopCause::solver_failures);
}

TEST_CASE("Control runtime: a new route starts the controller's plan again and keeps the learned ground",
  "[control_runtime]")
{
  auto runtime = runtime_with();

  runtime.follow_waypoints({ { 0.0, 0.0 }, { 50.0, 0.0 } }, control::PathClosure::open, {});

  CHECK(runtime.controller().resets == 1);
  CHECK(runtime.ground_estimator().resets == 0);
  CHECK(std::as_const(runtime).guidance().status().mode == control::GuidanceMode::waypoints);
}

TEST_CASE("Control runtime: a reset forgets the last cycle", "[control_runtime]")
{
  auto runtime = runtime_with();
  REQUIRE(runtime.cycle(cycle_at(0.0)).has_value());
  REQUIRE(runtime.last_estimate().has_value());

  runtime.reset();

  CHECK(runtime.command().acceleration == 0.0);
  CHECK(runtime.reference().points.empty());
  CHECK_FALSE(runtime.last_estimate().has_value());
  CHECK(runtime.controller().resets == 1);
  CHECK(runtime.ground_estimator().resets == 1);
}

// The vehicle here is the kinematic model of the controller, so the test needs nothing but the control library.
TEST_CASE("Control runtime: it drives a vehicle along a route to its end", "[control_runtime]")
{
  using Model = control::TerrainAwareModel<control::AckermannModel>;
  const Model vehicle{};
  constexpr double period = 0.05;
  control::ControlRuntime runtime{ control::GuidanceParams{}, control::MpcController<Model>{ vehicle, {} } };
  runtime.follow_waypoints({ { 0.0, 0.0 }, { 25.0, 0.0 }, { 45.0, 15.0 }, { 65.0, 15.0 } },
    control::PathClosure::open,
    control::SpeedProfileParams{ .cruise_speed = 5.0 });

  control::VehicleState state;
  double largest_lateral_error = 0.0;
  const auto& status = std::as_const(runtime).guidance().status();
  for (double time = 0.0; time < 60.0 and not status.arrived; time += period) {
    const auto command = runtime.cycle(cycle_at(time, state));
    REQUIRE(command.has_value());
    largest_lateral_error = std::max(largest_lateral_error, std::abs(status.lateral_error));
    state = control::step(vehicle, state, { .acceleration = command->acceleration, .turn = command->turn }, period);
    state.speed = std::max(0.0, state.speed);
  }

  CHECK(status.arrived);
  CHECK(status.waypoint_log.size() == 4);
  CHECK(largest_lateral_error < 0.5);
}

namespace {
auto on_route_at(double x, double y, double time, const Eigen::Vector2d& steps) -> control::ControlCycleInput
{
  auto estimate = control::exact_estimate({ .x = x, .y = y, .yaw = 0.0, .speed = 4.0 }, time);
  estimate.odom_to_map.translation = steps;
  control::ControlCycleInput input;
  input.estimate = estimate;
  input.elapsed = 0.1;
  input.time = time;
  return input;
}
}// namespace

TEST_CASE("Control runtime: at a step of the position, the controller and its reference stay where the vehicle was",
  "[control_runtime][jump]")
{
  control::ControlRuntime runtime{ control::GuidanceParams{}, RecordingController{} };
  runtime.follow_waypoints(
    { { 0, 0 }, { 100, 0 } }, control::PathClosure::open, control::SpeedProfileParams{ .cruise_speed = 4.0 });
  (void)runtime.cycle(on_route_at(20.0, 0.0, 1.0, { 0, 0 }));

  (void)runtime.cycle(on_route_at(21.4, 0.8, 1.1, { 1.0, 0.8 }));

  const auto& request = std::as_const(runtime).controller().requests.back();
  CHECK(request.estimate.state.x == Approx(20.4));
  CHECK(request.estimate.state.y == Approx(0.0).margin(1e-9));
  CHECK(request.reference.points.front().x == Approx(20.4).margin(0.01));
  CHECK(std::as_const(runtime).guidance().status().progress == Approx(21.4).margin(0.01));
  CHECK(runtime.last_estimate()->state.x == Approx(21.4));
}

TEST_CASE("Control runtime: a step of the position runs out as fast as the smoothing of the guidance allows",
  "[control_runtime][jump]")
{
  const auto left_after_a_second = [](double acceleration) {
    control::ControlRuntime runtime{ control::GuidanceParams{ .smoothing = { .acceleration = acceleration } },
      RecordingController{} };
    runtime.follow_waypoints(
      { { 0, 0 }, { 100, 0 } }, control::PathClosure::open, control::SpeedProfileParams{ .cruise_speed = 4.0 });
    (void)runtime.cycle(on_route_at(20.0, 0.0, 1.0, { 0, 0 }));
    (void)runtime.cycle(on_route_at(20.4, 0.8, 1.1, { 0, 0.8 }));
    (void)runtime.cycle(on_route_at(24.4, 0.8, 2.1, { 0, 0.8 }));
    return 0.8 - std::as_const(runtime).controller().requests.back().estimate.state.y;
  };

  CHECK(left_after_a_second(0.5) > 0.3);
  CHECK(left_after_a_second(10.0) == Approx(0.0).margin(1e-9));
}

TEST_CASE("Control runtime: a ground reading stays beside the vehicle on the local map when the position steps",
  "[control_runtime][ground_readings][local_map][odom]")
{
  auto runtime = runtime_with();
  runtime.set_ground_recorder(recorder_params);
  runtime.set_local_map(control::LocalMap{ std::nullopt,
    { .ground = control::GroundCapability{ .terrain = {}, .body = {}, .limits = {} } },
    {},
    {},
    {} });
  costmap::GroundMap dry;
  dry.set_source("terrain", control::terrain_source({}, 0.7));
  dry.set_source("surface", control::surface_source({}, 0.7));
  runtime.set_ground_snapshot(std::make_shared<const costmap::GroundSnapshot>(
    costmap::snapshot_of(dry, {}, costmap::GridGeometry::around({}, 100.0, 0.5))));
  const control::FrameTransform step{ .translation = { 10.0, 0.0 } };
  const auto measure = [&](double x, const control::GroundReadings& readings) {
    runtime.ground_estimator().next_readings = readings;
    auto input = cycle_at(0.0, { .x = x, .speed = 2.0 });
    input.estimate.odom_to_map = step;
    REQUIRE(runtime.cycle(input).has_value());
  };
  const auto cost = [&](double x) { return runtime.guidance().local_costmap()->at(x, 0.1)->value; };

  measure(10.2, slide_reading);
  measure(10.8, {});

  CHECK(cost(0.2) > cost(5.2) + 10.0);
  const auto readings = runtime.take_ground_readings();
  REQUIRE(readings.size() == 1);
  CHECK(readings.front().pose.x == Approx(10.2));
}

namespace {
// Asks for a route to the west with a vehicle at the origin whose nose points east.
auto backing_runtime() -> RecordingRuntime
{
  RecordingRuntime runtime{ control::GuidanceParams{}, RecordingController{} };
  runtime.set_travel_direction(control::TravelDirection::reverse);
  runtime.follow_waypoints({ { 0.0, 0.0 }, { -50.0, 0.0 } },
    control::PathClosure::open,
    control::SpeedProfileParams{ .cruise_speed = 5.0, .max_reverse_speed = 1.5 });
  return runtime;
}
}// namespace

TEST_CASE("Control runtime: in reverse, the controller and the ground estimator see a vehicle that drives forward",
  "[control_runtime][reverse]")
{
  auto runtime = backing_runtime();
  auto input = cycle_at(0.0, { .speed = -1.0 });
  input.turn = control::Reading{ .value = 0.2 };
  input.wheel_speed = control::Reading{ .value = -1.1 };
  input.imu = control::ImuReading{ .longitudinal_acceleration = -0.5 };

  REQUIRE(runtime.cycle(input).has_value());

  const auto& request = runtime.controller().requests.back();
  CHECK(request.estimate.state.speed == 1.0);
  CHECK(std::cos(request.estimate.state.yaw) == Approx(-1.0));
  CHECK(request.imu->longitudinal_acceleration == 0.5);
  for (const auto& point : request.reference.points) { CHECK(point.speed >= 0.0); }
  const auto& seen = runtime.ground_estimator().inputs.back();
  CHECK(seen.estimate.state.speed == 1.0);
  CHECK(seen.turn->value == -0.2);
  CHECK(seen.wheel_speed->value == 1.1);
}

TEST_CASE("Control runtime: in reverse, the drive gets the reverse gear and the steering of the front wheels",
  "[control_runtime][reverse]")
{
  auto runtime = backing_runtime();

  const auto command = runtime.cycle(cycle_at(0.0, { .speed = -1.0 }));

  REQUIRE(command.has_value());
  CHECK(command->direction == control::TravelDirection::reverse);
  CHECK(command->acceleration == 1.0);
  CHECK(command->turn == -0.1);
}

TEST_CASE("Control runtime: in reverse, it reports the plan on the body of the vehicle", "[control_runtime][reverse]")
{
  auto runtime = backing_runtime();
  REQUIRE(runtime.cycle(cycle_at(0.0, { .speed = -1.0 })).has_value());

  CHECK(runtime.measured_state().speed == -1.0);
  CHECK(runtime.command() == control::ControlInput{ .acceleration = -1.0, .turn = -0.1 });
  CHECK(runtime.last_output().command == runtime.command());
  const auto& next = runtime.reference().points.back();
  CHECK(next.x < 0.0);
  CHECK(next.speed < 0.0);
  CHECK(std::cos(next.yaw) == Approx(1.0));
}

TEST_CASE("Control runtime: in reverse, side drives back up and turn the same way as forward",
  "[control_runtime][reverse]")
{
  control::ControlRuntime runtime{
    control::GuidanceParams{},
    RecordingController{},
    control::NoGroundEstimator{},
    control::SideSpeedDrive{ { .slip_lead = 1.0 } }
  };
  runtime.set_travel_direction(control::TravelDirection::reverse);
  runtime.guidance().command_heading_speed({ .heading = std::numbers::pi, .speed = 1.0 });

  const auto command = runtime.cycle(cycle_at(0.0, { .speed = -1.0 }));

  REQUIRE(command.has_value());
  CHECK(command->speed == Approx(-1.05));
  CHECK(command->yaw_rate == 0.1);
}

TEST_CASE("Control runtime: it refuses to change the direction of travel while the vehicle moves",
  "[control_runtime][reverse]")
{
  auto runtime = runtime_with();
  REQUIRE(runtime.cycle(cycle_at(0.0, { .speed = 2.0 })).has_value());

  CHECK_THROWS_AS(runtime.set_travel_direction(control::TravelDirection::reverse), std::logic_error);
  CHECK(runtime.travel_direction() == control::TravelDirection::forward);

  REQUIRE(runtime.cycle(cycle_at(0.05, { .speed = 0.0 })).has_value());
  runtime.set_travel_direction(control::TravelDirection::reverse);
  CHECK(runtime.travel_direction() == control::TravelDirection::reverse);
}

TEST_CASE("Control runtime: after a change of the direction, the controller starts from the command of the drive",
  "[control_runtime][reverse]")
{
  auto runtime = runtime_with();
  REQUIRE(runtime.cycle(cycle_at(0.0)).has_value());

  runtime.set_travel_direction(control::TravelDirection::reverse);
  REQUIRE(runtime.cycle(cycle_at(0.05)).has_value());

  const auto& previous = runtime.controller().requests.back().previous_command;
  CHECK(previous == control::ControlInput{ .acceleration = 1.0, .turn = -0.1 });
}

TEST_CASE("Control runtime: without a position, a vehicle that backs up is carried on toward its tail",
  "[control_runtime][reverse][estimate_lost]")
{
  auto runtime = backing_runtime();
  REQUIRE(runtime.cycle(cycle_at(0.0, { .x = -10.0, .speed = -1.0 })).has_value());
  auto lost = cycle_at(0.05, { .x = 500.0, .speed = -1.0 });
  lost.estimate.status.position = control::EstimateStatus::invalid;

  REQUIRE(runtime.cycle(lost).has_value());

  CHECK(runtime.controller().requests.back().estimate.state.x == Approx(-10.05));
}

TEST_CASE("Control runtime: a reset takes the vehicle back to forward travel", "[control_runtime][reverse]")
{
  auto runtime = backing_runtime();
  REQUIRE(runtime.cycle(cycle_at(0.0, { .speed = -1.0 })).has_value());

  runtime.reset();

  CHECK(runtime.travel_direction() == control::TravelDirection::forward);
  CHECK(runtime.reference().points.empty());
  REQUIRE(runtime.cycle(cycle_at(0.0, { .speed = 1.0 })).has_value());
  CHECK(runtime.controller().requests.back().estimate.state.speed == 1.0);
}
