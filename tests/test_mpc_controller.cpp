#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <optional>
#include <numbers>
#include <utility>

#include "control/mpc_controller.hpp"
#include "control/terrain_aware_model.hpp"
#include "control/side_grip.hpp"

using Catch::Approx;

namespace {
using AckermannMpc = control::MpcController<control::AckermannModel>;
using SkidSteerMpc = control::MpcController<control::SkidSteerModel>;

auto make_ackermann_mpc() -> AckermannMpc { return AckermannMpc{ control::AckermannModel{}, control::MpcConfig{} }; }

auto make_skid_steer_mpc() -> SkidSteerMpc
{
  control::MpcConfig config;
  config.longitudinal = { .max_acceleration = 1.5, .max_deceleration = 3.0, .max_speed = 4.0 };
  config.weights.turn = 0.5;
  config.weights.turn_rate = 0.5;
  return SkidSteerMpc{ control::SkidSteerModel{ .track_width = 1.2, .max_side_speed = 4.0 }, config };
}

auto straight_reference(double speed, int steps, double dt) -> control::ReferenceTrajectory
{
  control::ReferenceTrajectory reference;
  for (int k = 0; k <= steps; ++k) {
    reference.points.push_back({ .x = speed * dt * k, .y = 0.0, .yaw = 0.0, .speed = speed, .curvature = 0.0 });
  }
  return reference;
}

auto heading_reference(double heading, double speed, int steps) -> control::ReferenceTrajectory
{
  control::ReferenceTrajectory reference{ .points = {}, .tracking = control::TrackingMode::heading_speed };
  for (int k = 0; k <= steps; ++k) { reference.points.push_back({ .yaw = heading, .speed = speed }); }
  return reference;
}

auto request_for(const control::VehicleState& state, control::ReferenceTrajectory reference) -> control::ControlRequest
{
  return control::ControlRequest{ .estimate = control::exact_estimate(state, 0.0), .reference = std::move(reference), .previous_command = {}, .elapsed = 0.05 };
}
}// namespace

TEST_CASE("MPC commands no correction when exactly on a straight reference", "[mpc]")
{
  auto controller = make_ackermann_mpc();

  const auto output = controller.compute(
    request_for({ .speed = 5.0 }, straight_reference(5.0, controller.horizon_steps(), controller.step_dt())));

  CHECK(control::is_usable(output.diagnostics.status));
  CHECK(output.command.turn == Approx(0.0).margin(1e-3));
  CHECK(output.command.acceleration == Approx(0.0).margin(1e-2));
  CHECK(output.predicted_states.size() == static_cast<std::size_t>(controller.horizon_steps() + 1));
}

TEST_CASE("MPC steers right when the vehicle is left of the path, converging over the horizon", "[mpc]")
{
  auto controller = make_ackermann_mpc();

  const auto output = controller.compute(
    request_for({ .y = 1.0, .speed = 5.0 }, straight_reference(5.0, controller.horizon_steps(), controller.step_dt())));

  CHECK(output.command.turn < -0.01);
  CHECK(std::abs(output.predicted_states.back().y) < 0.5);
}

TEST_CASE("MPC turns toward the path at least as fast per second at a short control period as at a long one", "[mpc]")
{
  const auto turn_rate_at = [](double control_period) {
    auto controller = make_ackermann_mpc();
    auto request =
      request_for({ .y = 1.0, .speed = 5.0 }, straight_reference(5.0, controller.horizon_steps(), controller.step_dt()));
    request.elapsed = control_period;
    return controller.compute(request).command.turn / control_period;
  };

  const double long_period_rate = turn_rate_at(0.05);
  const double short_period_rate = turn_rate_at(0.005);

  REQUIRE(long_period_rate < 0.0);
  CHECK(short_period_rate <= 0.9 * long_period_rate);
}

TEST_CASE("MPC accelerates within the limit when slower than the reference", "[mpc]")
{
  auto controller = make_ackermann_mpc();

  const auto output = controller.compute(
    request_for({ .speed = 2.0 }, straight_reference(6.0, controller.horizon_steps(), controller.step_dt())));

  CHECK(output.command.acceleration > 0.1);
  CHECK(output.command.acceleration <= Approx(controller.config().longitudinal.max_acceleration));
}

TEST_CASE("MPC turns toward a heading command within steering angle and rate limits", "[mpc]")
{
  auto controller = make_ackermann_mpc();
  const auto& model = controller.model();
  auto request = request_for({ .speed = 5.0 }, heading_reference(std::numbers::pi / 2.0, 5.0, controller.horizon_steps()));
  request.previous_command = { .acceleration = 0.0, .turn = 0.1 };

  const auto output = controller.compute(request);

  CHECK(output.command.turn > request.previous_command.turn);
  CHECK(output.command.turn <= Approx(model.max_steering_angle));
  CHECK(std::abs(output.command.turn - request.previous_command.turn)
        <= Approx(model.max_steering_rate * request.elapsed).margin(1e-4));
}

TEST_CASE("Skid-steer MPC pivots toward a heading command at standstill without driving forward", "[mpc]")
{
  auto controller = make_skid_steer_mpc();

  const auto output = controller.compute(
    request_for({ .speed = 0.0 }, heading_reference(std::numbers::pi / 2.0, 0.0, controller.horizon_steps())));

  CHECK(control::is_usable(output.diagnostics.status));
  CHECK(output.command.turn > 0.05);
  CHECK(output.command.acceleration == Approx(0.0).margin(0.05));
  CHECK(output.predicted_states.back().yaw == Approx(std::numbers::pi / 2.0).margin(0.2));
}

TEST_CASE("Skid-steer MPC trades speed for yaw rate to keep side speeds within limits", "[mpc]")
{
  auto controller = make_skid_steer_mpc();
  const auto& model = controller.model();
  const double tolerance = 0.05;

  const auto output = controller.compute(
    request_for({ .speed = 4.0 }, heading_reference(std::numbers::pi / 2.0, 4.0, controller.horizon_steps())));

  REQUIRE(output.predicted_inputs.size() == static_cast<std::size_t>(controller.horizon_steps()));
  for (std::size_t k = 0; k < output.predicted_inputs.size(); ++k) {
    const double speed = output.predicted_states[k].speed;
    const double differential = output.predicted_inputs[k].turn * model.track_width / 2.0;
    CHECK(std::abs(speed + differential) <= model.max_side_speed + tolerance);
    CHECK(std::abs(speed - differential) <= model.max_side_speed + tolerance);
  }
  CHECK(output.predicted_states.back().yaw > 0.5);
}

TEST_CASE("Skid-steer MPC respects the yaw rate limit", "[mpc]")
{
  auto controller = make_skid_steer_mpc();

  const auto output =
    controller.compute(request_for({ .speed = 0.0 }, heading_reference(std::numbers::pi, 0.0, controller.horizon_steps())));

  for (const auto& input : output.predicted_inputs) {
    CHECK(std::abs(input.turn) <= Approx(controller.model().max_yaw_rate));
  }
}

TEST_CASE("MPC holds a commanded speed against a road load it does not model", "[mpc][disturbance]")
{
  auto controller = make_ackermann_mpc();
  constexpr double unmodeled_load = 1.0;// for example mud, payload or headwind. The bicycle model predicts none of it.
  constexpr double dt = 0.05;
  control::VehicleState state{ .speed = 2.0 };
  control::ControlInput command{};

  for (int cycle = 0; cycle < 200; ++cycle) {
    const auto output = controller.compute({ .estimate = control::exact_estimate(state, 0.0),
      .reference = heading_reference(0.0, 2.0, controller.horizon_steps()),
      .previous_command = command,
      .elapsed = dt });
    command = output.command;
    state.speed += (command.acceleration - unmodeled_load) * dt;
  }

  CHECK(state.speed == Approx(2.0).margin(0.05));
  CHECK(command.acceleration == Approx(unmodeled_load).margin(0.05));
}

namespace {
// Drives the bicycle model's controller at 2 m/s against `load` for `cycles` cycles.
auto drive_against_load(AckermannMpc& controller, double load, int cycles) -> void
{
  constexpr double dt = 0.05;
  control::VehicleState state{ .speed = 2.0 };
  control::ControlInput command{};
  for (int cycle = 0; cycle < cycles; ++cycle) {
    const auto output = controller.compute({ .estimate = control::exact_estimate(state, 0.0),
      .reference = heading_reference(0.0, 2.0, controller.horizon_steps()),
      .previous_command = command,
      .elapsed = dt });
    command = output.command;
    state.speed += (command.acceleration - load) * dt;
  }
}
}// namespace

TEST_CASE("MPC reads the road load it learned, once the estimate has settled", "[mpc][disturbance][reading]")
{
  auto config = control::MpcConfig{};
  config.disturbance_time_constant = 0.5;
  AckermannMpc controller{ control::AckermannModel{}, config };

  drive_against_load(controller, 1.0, 10);
  CHECK_FALSE(controller.resistance_reading().has_value());

  drive_against_load(controller, 1.0, 200);
  const auto reading = controller.resistance_reading();
  REQUIRE(reading.has_value());
  CHECK(reading->value == Approx(1.0).margin(0.05));
}

TEST_CASE("The road load reading is as uncertain as the grade, the speed and the model", "[mpc][disturbance][reading]")
{
  auto config = control::MpcConfig{};
  config.disturbance_time_constant = 0.5;
  config.grade_tolerance = 0.01;
  config.resistance_model_tolerance = 0.05;
  config.speed_sensing_tolerance = 0.0;
  AckermannMpc controller{ control::AckermannModel{}, config };

  drive_against_load(controller, 1.0, 200);

  const auto reading = controller.resistance_reading();
  REQUIRE(reading.has_value());
  CHECK(reading->tolerance == Approx(std::hypot(control::standard_gravity * 0.01, 0.05)));
}

TEST_CASE("MPC gives the grip reading of the last observation with the IMU and attitude tolerances", "[mpc][grip][reading]")
{
  auto config = control::MpcConfig{};
  config.grip.nominal = 8.8;
  config.acceleration_tolerance = 0.05;
  config.grade_tolerance = 0.01;
  AckermannMpc controller{ control::AckermannModel{}, config };
  control::VehicleState state{ .speed = 6.0 };
  auto request = request_for(state, heading_reference(std::numbers::pi / 2.0, 6.0, controller.horizon_steps()));
  request.imu = control::ImuReading{ .longitudinal_acceleration = 0.0, .lateral_acceleration = 1.0, .yaw_rate = 0.3 };

  controller.compute(request);

  const auto reading = controller.grip_reading();
  REQUIRE(reading.has_value());
  CHECK(reading->tolerance >= std::hypot(0.05, control::standard_gravity * 0.01) - 1e-9);
}

namespace {
// Largest |v · yaw rate| over a solved horizon, as the model of the controller predicts it.
template<typename Controller> auto peak_predicted_lateral_acceleration(const Controller& controller,
  const control::ControllerOutput& output) -> double
{
  double peak = 0.0;
  for (std::size_t k = 0; k < output.predicted_inputs.size(); ++k) {
    const auto& state = output.predicted_states[k];
    const double yaw_rate = controller.model().derivative(state, output.predicted_inputs[k])[2];
    peak = std::max(peak, std::abs(state.speed * yaw_rate));
  }
  return peak;
}
}// namespace

TEST_CASE("MPC learns the grip from a measured slide and plans its cornering within it", "[mpc][grip]")
{
  // A turn at 0.3 rad/s at 6 m/s demands 1.8 m/s² from the tires. The IMU measures only 1.0: a slide.
  auto config = control::MpcConfig{};
  config.grip.nominal = 8.8;
  AckermannMpc controller{ control::AckermannModel{}, config };
  constexpr double dt = 0.05;
  control::VehicleState state{ .speed = 6.0 };
  control::ControllerOutput output;
  for (int cycle = 0; cycle < 40; ++cycle) {
    auto request = request_for(state, heading_reference(state.yaw + std::numbers::pi / 2.0, 6.0, controller.horizon_steps()));
    request.imu = control::ImuReading{ .longitudinal_acceleration = 0.0, .lateral_acceleration = 1.0, .yaw_rate = 0.3 };
    output = controller.compute(request);
    state.x += state.speed * std::cos(state.yaw) * dt;
    state.y += state.speed * std::sin(state.yaw) * dt;
    state.yaw += 0.3 * dt;
  }

  CHECK(controller.grip() == Approx(1.0).margin(0.1));
  REQUIRE(control::is_usable(output.diagnostics.status));
  CHECK(peak_predicted_lateral_acceleration(controller, output) <= controller.grip() + 0.1);
}

namespace {
// Corners at 0.3 rad/s at 6 m/s, which demands 1.8 m/s², for two seconds. The IMU measures 1.5 m/s² across, with the
// stated deviation of its lateral acceleration.
auto grip_after_cornering_shortfall(double lateral_deviation) -> double
{
  auto config = control::MpcConfig{};
  config.grip.nominal = 8.8;
  AckermannMpc controller{ control::AckermannModel{}, config };
  constexpr double dt = 0.05;
  control::VehicleState state{ .speed = 6.0 };
  for (int cycle = 0; cycle < 40; ++cycle) {
    const auto reference = heading_reference(state.yaw + std::numbers::pi / 2.0, 6.0, controller.horizon_steps());
    auto request = request_for(state, reference);
    request.imu = control::ImuReading{ .longitudinal_acceleration = 0.0,
      .lateral_acceleration = 1.5,
      .yaw_rate = 0.3,
      .deviations = { .lateral_acceleration = lateral_deviation } };
    controller.compute(request);
    state.x += state.speed * std::cos(state.yaw) * dt;
    state.y += state.speed * std::sin(state.yaw) * dt;
    state.yaw += 0.3 * dt;
  }
  return controller.grip();
}
}// namespace

TEST_CASE("MPC takes a cornering shortfall beyond its threshold for a slide when the IMU states no noise",
  "[mpc][grip]")
{
  CHECK(grip_after_cornering_shortfall(0.0) < 2.0);
}

TEST_CASE("MPC does not take a cornering shortfall that the stated IMU noise explains for a slide", "[mpc][grip]")
{
  CHECK(grip_after_cornering_shortfall(0.12) == Approx(8.8));
}

TEST_CASE("MPC learns the grip from an understeering slide, where the steering asks more than the gyro turns",
  "[mpc][grip]")
{
  // Steered at 0.25 rad at 6 m/s, the demand is about 3.8 m/s² of cornering. The tires deliver 1.0, and the yaw follows
  // them.
  auto config = control::MpcConfig{};
  config.grip.nominal = 8.8;
  AckermannMpc controller{ control::AckermannModel{}, config };
  constexpr double dt = 0.05;
  constexpr double delivered_yaw_rate = 1.0 / 6.0;
  control::VehicleState state{ .speed = 6.0 };
  for (int cycle = 0; cycle < 40; ++cycle) {
    auto request = request_for(state, heading_reference(state.yaw + std::numbers::pi / 2.0, 6.0, controller.horizon_steps()));
    request.measured_turn = control::Reading{ .value = 0.25 };
    request.imu =
      control::ImuReading{ .longitudinal_acceleration = 0.0, .lateral_acceleration = 1.0, .yaw_rate = delivered_yaw_rate };
    controller.compute(request);
    state.x += state.speed * std::cos(state.yaw) * dt;
    state.y += state.speed * std::sin(state.yaw) * dt;
    state.yaw += delivered_yaw_rate * dt;
  }

  CHECK(controller.grip() == Approx(1.0).margin(0.1));
}

TEST_CASE("MPC learns the grip from understeer at low speed, where the cornering shortfall is small", "[mpc][grip]")
{
  // At 1.2 m/s, steered at 0.5 rad, the gyro turns at a third of the rate that the steering demands. Only 0.1 m/s² of
  // cornering is missing, but the tires are at their grip: they pass the 1 m/s² of drive that the IMU measures.
  auto config = control::MpcConfig{};
  config.grip.nominal = 8.8;
  AckermannMpc controller{ control::AckermannModel{}, config };
  constexpr double dt = 0.05;
  constexpr double gyro_yaw_rate = 0.08;
  control::VehicleState state{ .speed = 1.2 };
  for (int cycle = 0; cycle < 40; ++cycle) {
    auto request = request_for(state, heading_reference(state.yaw + std::numbers::pi / 2.0, 3.0, controller.horizon_steps()));
    request.previous_command = { .acceleration = 1.2, .turn = 0.5 };
    request.measured_turn = control::Reading{ .value = 0.5 };
    request.imu = control::ImuReading{ .longitudinal_acceleration = 1.0,
      .lateral_acceleration = state.speed * gyro_yaw_rate,
      .yaw_rate = gyro_yaw_rate };
    controller.compute(request);
    state.x += state.speed * std::cos(state.yaw) * dt;
    state.y += state.speed * std::sin(state.yaw) * dt;
    state.yaw += gyro_yaw_rate * dt;
  }

  CHECK(controller.grip() == Approx(1.0).margin(0.1));
}

TEST_CASE("MPC does not take its steering model's error for a slide", "[mpc][grip]")
{
  // The true wheelbase is 15% longer than the model wheelbase. The steering demands 15% more cornering than the gyro
  // shows.
  auto config = control::MpcConfig{};
  config.grip.nominal = 8.8;
  const control::AckermannModel model{};
  AckermannMpc controller{ model, config };
  constexpr double dt = 0.05;
  constexpr double steering = 0.25;
  control::VehicleState state{ .speed = 6.0 };
  const double gyro_yaw_rate = state.speed * std::tan(steering) / (1.15 * model.wheelbase);
  for (int cycle = 0; cycle < 40; ++cycle) {
    auto request = request_for(state, heading_reference(state.yaw + std::numbers::pi / 2.0, 6.0, controller.horizon_steps()));
    request.measured_turn = control::Reading{ .value = steering };
    request.imu = control::ImuReading{ .longitudinal_acceleration = 0.0,
      .lateral_acceleration = state.speed * gyro_yaw_rate,
      .yaw_rate = gyro_yaw_rate };
    controller.compute(request);
    state.x += state.speed * std::cos(state.yaw) * dt;
    state.y += state.speed * std::sin(state.yaw) * dt;
    state.yaw += gyro_yaw_rate * dt;
  }

  CHECK(controller.grip() == Approx(8.8));
}

TEST_CASE("MPC does not take a steering reading within its stated deviation for understeer", "[mpc][grip]")
{
  // The steering sensor reads 0.05 rad more than the wheels turn and states that deviation. The gyro shows the true
  // turn.
  auto config = control::MpcConfig{};
  config.grip.nominal = 8.8;
  const control::AckermannModel model{};
  AckermannMpc controller{ model, config };
  constexpr double dt = 0.05;
  constexpr double steering = 0.1;
  constexpr double sensor_error = 0.05;
  control::VehicleState state{ .speed = 6.0 };
  const double yaw_rate = state.speed * std::tan(steering) / model.wheelbase;
  for (int cycle = 0; cycle < 40; ++cycle) {
    auto request = request_for(state, heading_reference(state.yaw + std::numbers::pi / 2.0, 6.0, controller.horizon_steps()));
    request.measured_turn = control::Reading{ .value = steering + sensor_error, .standard_deviation = sensor_error };
    request.imu = control::ImuReading{ .longitudinal_acceleration = 0.0,
      .lateral_acceleration = state.speed * yaw_rate,
      .yaw_rate = yaw_rate };
    controller.compute(request);
    state.x += state.speed * std::cos(state.yaw) * dt;
    state.y += state.speed * std::sin(state.yaw) * dt;
    state.yaw += yaw_rate * dt;
  }

  CHECK(controller.grip() == Approx(8.8));
}

TEST_CASE("MPC does not take a gyro that turns against a steering reading near zero for understeer", "[mpc][grip]")
{
  // The steering sensor reads −0.05 rad and states that deviation: the wheels can point straight ahead. The vehicle
  // turns gently to the left.
  auto config = control::MpcConfig{};
  config.grip.nominal = 8.8;
  const control::AckermannModel model{};
  AckermannMpc controller{ model, config };
  constexpr double dt = 0.05;
  control::VehicleState state{ .speed = 6.0 };
  constexpr double yaw_rate = 0.05;
  for (int cycle = 0; cycle < 40; ++cycle) {
    auto request = request_for(state, heading_reference(state.yaw + 0.1, 6.0, controller.horizon_steps()));
    request.measured_turn = control::Reading{ .value = -0.05, .standard_deviation = 0.05 };
    request.imu = control::ImuReading{ .longitudinal_acceleration = 0.0,
      .lateral_acceleration = state.speed * yaw_rate,
      .yaw_rate = yaw_rate };
    controller.compute(request);
    state.x += state.speed * std::cos(state.yaw) * dt;
    state.y += state.speed * std::sin(state.yaw) * dt;
    state.yaw += yaw_rate * dt;
  }

  CHECK(controller.grip() == Approx(8.8));
}

namespace {
// Drives straight ahead for two seconds with a demand of 2.5 m/s². The IMU measures 1.0, and the wheels read
// `wheel_lead` faster than the ground.
auto grip_after_straight_drive(double wheel_lead) -> double
{
  auto config = control::MpcConfig{};
  config.grip.nominal = 8.8;
  AckermannMpc controller{ control::AckermannModel{}, config };
  constexpr double dt = 0.05;
  control::VehicleState state{ .speed = 3.0 };
  for (int cycle = 0; cycle < 40; ++cycle) {
    auto request = request_for(state, heading_reference(state.yaw, 10.0, controller.horizon_steps()));
    request.previous_command = { .acceleration = 2.5, .turn = 0.0 };
    request.measured_turn = control::Reading{ .value = 0.0 };
    request.wheel_speed = control::Reading{ .value = state.speed + wheel_lead };
    request.imu = control::ImuReading{ .longitudinal_acceleration = 1.0, .lateral_acceleration = 0.0, .yaw_rate = 0.0 };
    controller.compute(request);
    state.x += state.speed * dt;
    state.speed += 1.0 * dt;
  }
  return controller.grip();
}
}// namespace

TEST_CASE("MPC learns the grip from its wheels spinning faster than the ground", "[mpc][grip]")
{
  CHECK(grip_after_straight_drive(1.5) == Approx(1.0).margin(0.1));
}

TEST_CASE("MPC does not take wheel-speed noise for a slip", "[mpc][grip]")
{
  CHECK(grip_after_straight_drive(0.1) == Approx(8.8));
}

TEST_CASE("MPC compares the wheel speed with the estimate at the time of the estimate", "[mpc][grip]")
{
  // The estimate is 0.3 s old while the vehicle speeds up at 2 m/s². The wheels roll without slip, so their fresh
  // reading leads the old speed by 0.6 m/s.
  auto config = control::MpcConfig{};
  config.grip.nominal = 8.8;
  AckermannMpc controller{ control::AckermannModel{}, config };
  constexpr double dt = 0.05;
  constexpr double acceleration = 2.0;
  constexpr double estimate_age = 0.3;
  const auto speed_at = [](double time) { return 3.0 + acceleration * time; };
  for (int cycle = 0; cycle < 40; ++cycle) {
    const double time = 1.0 + dt * cycle;
    const control::VehicleState estimated{ .speed = speed_at(time - estimate_age) };
    auto request = request_for(estimated, heading_reference(0.0, 10.0, controller.horizon_steps()));
    request.estimate.valid_at = time - estimate_age;
    request.time = time;
    request.previous_command = { .acceleration = acceleration, .turn = 0.0 };
    request.measured_turn = control::Reading{ .value = 0.0, .measured_at = time };
    request.wheel_speed = control::Reading{ .value = speed_at(time), .measured_at = time };
    request.imu = control::ImuReading{ .longitudinal_acceleration = acceleration, .lateral_acceleration = 0.0, .yaw_rate = 0.0 };
    controller.compute(request);
  }

  CHECK(controller.grip() == Approx(8.8));
}

namespace {
constexpr double slip_test_stiffness = 27.0;
constexpr double slip_test_ice = 1.47;
constexpr double slip_test_drive = 1.1;

// Drives straight ahead for half a second. The wheels slip as a brush-model tire that passes 1.1 m/s² on ice, far below
// its peak. The IMU reads `imu_drive`, and the drive sensor (if any) reads `measured`.
auto grip_after_slipping_on_ice(double imu_drive,
  std::optional<control::DriveMeasurement> measured,
  double speed_tolerance = 0.0,
  double speed_deviation = 0.0) -> double
{
  auto config = control::MpcConfig{};
  config.grip.nominal = 8.8;
  config.grip.tire_stiffness = slip_test_stiffness;
  config.grip.slip_min_drive = 0.2;
  config.slip_ratio_tolerance = 0.0005;
  config.speed_sensing_tolerance = speed_tolerance;
  AckermannMpc controller{ control::AckermannModel{}, config };
  const double slip_ratio = (1.0 - std::cbrt(1.0 - slip_test_drive / slip_test_ice)) * 3.0 * slip_test_ice
                            / (control::standard_gravity * slip_test_stiffness);
  constexpr double dt = 0.05;
  control::VehicleState state{ .speed = 3.0 };
  for (int cycle = 0; cycle < 10; ++cycle) {
    auto request = request_for(state, heading_reference(state.yaw, 10.0, controller.horizon_steps()));
    request.previous_command = { .acceleration = slip_test_drive, .turn = 0.0 };
    request.measured_turn = control::Reading{ .value = 0.0 };
    request.wheel_speed =
      control::Reading{ .value = state.speed * (1.0 + slip_ratio), .standard_deviation = speed_deviation };
    request.estimate.speed_variance = speed_deviation * speed_deviation;
    request.drive = measured;
    request.imu = control::ImuReading{ .longitudinal_acceleration = imu_drive, .lateral_acceleration = 0.0, .yaw_rate = 0.0 };
    controller.compute(request);
    state.x += state.speed * dt;
    state.speed += slip_test_drive * dt;
  }
  return controller.grip();
}
}// namespace

TEST_CASE("MPC reads the slip of driven wheels against their own speed, as tires slip", "[mpc][grip]")
{
  // While driving, the slip of a tire is the lead of the wheel over the ground, as a fraction of the wheel speed.
  auto config = control::MpcConfig{};
  config.grip.nominal = 8.8;
  config.grip.tire_stiffness = slip_test_stiffness;
  config.grip.slip_min_drive = 0.2;
  config.slip_ratio_tolerance = 0.0005;
  AckermannMpc controller{ control::AckermannModel{}, config };
  constexpr double dry = 7.0;
  constexpr double drive = 2.4;
  const double slip_ratio =
    (1.0 - std::cbrt(1.0 - drive / dry)) * 3.0 * dry / (control::standard_gravity * slip_test_stiffness);
  const control::VehicleState state{ .speed = 3.0 };
  auto request = request_for(state, heading_reference(state.yaw, 10.0, controller.horizon_steps()));
  request.previous_command = { .acceleration = drive, .turn = 0.0 };
  request.measured_turn = control::Reading{ .value = 0.0 };
  request.wheel_speed = control::Reading{ .value = state.speed / (1.0 - slip_ratio) };
  request.drive = control::DriveMeasurement{ .value = drive, .tolerance = 0.0 };
  request.imu = control::ImuReading{ .longitudinal_acceleration = drive, .lateral_acceleration = 0.0, .yaw_rate = 0.0 };

  controller.compute(request);

  CHECK(controller.grip() == Approx(dry).epsilon(0.02));
}

TEST_CASE("MPC does not read for grip the slip of a vehicle that turns faster than its slip reading allows",
  "[mpc][grip]")
{
  // A skid-steer turns with opposite forces on its sides. Their slips do not show the net drive.
  auto config = control::MpcConfig{};
  config.grip.nominal = 8.8;
  config.grip.tire_stiffness = slip_test_stiffness;
  config.grip.slip_min_drive = 0.2;
  config.slip_ratio_tolerance = 0.0005;
  config.slip_max_yaw_rate = 0.2;
  AckermannMpc controller{ control::AckermannModel{}, config };
  constexpr double dry = 7.0;
  constexpr double drive = 2.4;
  constexpr double yaw_rate = 0.5;
  const double slip_ratio =
    (1.0 - std::cbrt(1.0 - drive / dry)) * 3.0 * dry / (control::standard_gravity * slip_test_stiffness);
  const control::VehicleState state{ .speed = 3.0 };
  auto request = request_for(state, heading_reference(state.yaw, 10.0, controller.horizon_steps()));
  request.previous_command = { .acceleration = drive, .turn = 0.0 };
  request.wheel_speed = control::Reading{ .value = state.speed / (1.0 - slip_ratio) };
  request.drive = control::DriveMeasurement{ .value = drive, .tolerance = 0.0 };
  request.imu = control::ImuReading{
    .longitudinal_acceleration = drive, .lateral_acceleration = state.speed * yaw_rate, .yaw_rate = yaw_rate
  };

  controller.compute(request);

  CHECK(controller.grip() == Approx(8.8));
}

TEST_CASE("MPC learns the grip from wheels slipping more than a measured drive explains, before they slide",
  "[mpc][grip]")
{
  // From the IMU and the load model, the drive is 0.5. The drive sensor measures 1.1.
  const double grip = grip_after_slipping_on_ice(0.5, control::DriveMeasurement{ .value = 1.1, .tolerance = 0.02 });

  CHECK(grip == Approx(slip_test_ice).epsilon(0.02));
}

TEST_CASE("MPC does not read for grip a slip its speed sensors' noise could explain", "[mpc][grip]")
{
  // Ground and wheel speeds each within 0.2 m/s. At 3 m/s that hides a slip ratio of more than 10%.
  const auto measured = control::DriveMeasurement{ .value = 1.1, .tolerance = 0.02 };

  CHECK(grip_after_slipping_on_ice(slip_test_drive, measured, 0.2) == Approx(8.8));
}

TEST_CASE("MPC does not read for grip a slip that the stated deviations of its speeds could explain", "[mpc][grip]")
{
  const auto measured = control::DriveMeasurement{ .value = 1.1, .tolerance = 0.02 };

  CHECK(grip_after_slipping_on_ice(slip_test_drive, measured, 0.0, 0.15) == Approx(8.8));
}

TEST_CASE("MPC without a drive measurement reads the slip only within the wide tolerance of the drive it infers",
  "[mpc][grip]")
{
  // The inferred drive is correct, but its tolerance is too large to show the bend of the tire curve.
  CHECK(grip_after_slipping_on_ice(slip_test_drive, std::nullopt) == Approx(8.8));
}

TEST_CASE("MPC counts only the braking the IMU measured, not what it commanded, when learning the grip from a slide",
  "[mpc][grip]")
{
  // Hard braking on ice into a turn: 3 m/s² commanded, 1 m/s² measured, and 0.5 m/s² of the 1.8 m/s² cornering.
  auto config = control::MpcConfig{};
  config.grip.nominal = 8.8;
  AckermannMpc controller{ control::AckermannModel{}, config };
  constexpr double dt = 0.05;
  control::VehicleState state{ .speed = 6.0 };
  for (int cycle = 0; cycle < 40; ++cycle) {
    auto request = request_for(state, heading_reference(state.yaw + std::numbers::pi / 2.0, 6.0, controller.horizon_steps()));
    request.previous_command = { .acceleration = -3.0, .turn = 0.3 };
    request.imu = control::ImuReading{ .longitudinal_acceleration = -1.0, .lateral_acceleration = 0.5, .yaw_rate = 0.3 };
    controller.compute(request);
    state.x += state.speed * std::cos(state.yaw) * dt;
    state.y += state.speed * std::sin(state.yaw) * dt;
    state.yaw += 0.3 * dt;
  }

  CHECK(controller.grip() == Approx(std::hypot(1.0, 0.5)).margin(0.1));
}

TEST_CASE("MPC on a side slope keeps cornering plus the slope's pull within the grip", "[mpc][grip]")
{
  // 2 m/s² of grip. The slope pulls 1 m/s² to the right, so a left turn can use only the rest of the tire force.
  auto config = control::MpcConfig{};
  config.grip = { .nominal = 2.0 };
  config.grip_margin = 1.0;
  AckermannMpc controller{ control::AckermannModel{}, config };
  auto request = request_for({ .speed = 6.0 }, heading_reference(std::numbers::pi / 2.0, 6.0, controller.horizon_steps()));
  request.imu = control::ImuReading{ .lateral_gravity = -1.0 };

  const auto output = controller.compute(request);

  REQUIRE(control::is_usable(output.diagnostics.status));
  CHECK(peak_predicted_lateral_acceleration(controller, output) <= 2.0 - 1.0 + 0.1);
}

TEST_CASE("MPC drives straight ahead with the whole of its grip margin", "[mpc][grip]")
{
  // 2 m/s² of grip with a 0.9 margin: a climb or a hard launch can use 1.8 m/s² of drive.
  auto config = control::MpcConfig{};
  config.grip = { .nominal = 2.0 };
  config.grip_margin = 0.9;
  config.longitudinal.max_acceleration = 5.0;
  AckermannMpc controller{ control::AckermannModel{}, config };

  const auto output =
    controller.compute(request_for({ .speed = 5.0 }, heading_reference(0.0, 15.0, controller.horizon_steps())));

  REQUIRE(control::is_usable(output.diagnostics.status));
  double most_drive = 0.0;
  for (const auto& input : output.predicted_inputs) { most_drive = std::max(most_drive, input.acceleration); }
  CHECK(most_drive == Approx(1.8).margin(0.03));
}

TEST_CASE("MPC climbing across a side slope drives with nearly all the grip the slope's pull leaves", "[mpc][grip]")
{
  // 2 m/s² of grip with a 0.9 margin, and 0.3 m/s² of it holds the vehicle against the slope. A circle leaves sqrt(1.8²
  // − 0.3²) ≈ 1.77 m/s² for the drive. The wheels stay straight, so the vehicle cannot turn down the slope to let the
  // slope pull turn it.
  auto config = control::MpcConfig{};
  config.grip = { .nominal = 2.0 };
  config.grip_margin = 0.9;
  config.longitudinal.max_acceleration = 5.0;
  AckermannMpc controller{ control::AckermannModel{ .max_steering_angle = 1e-6 }, config };
  auto request = request_for({ .speed = 5.0 }, heading_reference(0.0, 15.0, controller.horizon_steps()));
  request.imu = control::ImuReading{ .lateral_gravity = -0.3 };

  const auto output = controller.compute(request);

  REQUIRE(control::is_usable(output.diagnostics.status));
  double most_drive = 0.0;
  for (const auto& input : output.predicted_inputs) { most_drive = std::max(most_drive, input.acceleration); }
  CHECK(most_drive >= 0.98 * std::sqrt(1.8 * 1.8 - 0.3 * 0.3));
  CHECK(most_drive <= std::sqrt(1.8 * 1.8 - 0.3 * 0.3) + 0.03);
}

TEST_CASE("MPC without a measured slide corners as hard as its steering allows", "[mpc][grip]")
{
  auto config = control::MpcConfig{};
  config.grip.nominal = 8.8;
  AckermannMpc controller{ control::AckermannModel{}, config };

  const auto output = controller.compute(
    request_for({ .speed = 6.0 }, heading_reference(std::numbers::pi / 2.0, 6.0, controller.horizon_steps())));

  CHECK(controller.grip() == Approx(8.8));
  CHECK(peak_predicted_lateral_acceleration(controller, output) > 3.0);
}

namespace {
// Ice under the default Ackermann vehicle: μ = 0.9 × 0.12.
constexpr double ice_grip = 0.9 * 0.12 * control::standard_gravity;

// The controller's copy of the default Ackermann vehicle on two axles: the center of mass halfway between the axles,
// 0.6 m above the ground, and a yaw inertia of 2500 kg·m² for 1500 kg.
auto axle_grip_config(double grip) -> control::MpcConfig
{
  auto config = control::MpcConfig{};
  config.grip = { .nominal = grip };
  config.grip_margin = 0.9;
  config.axle_grip = control::AxleGripLayout{};
  return config;
}

auto first_steering_rate(const control::ControllerOutput& output, const control::ControlRequest& request) -> double
{
  return std::abs(output.command.turn - request.previous_command.turn) / request.elapsed;
}

auto most_braking(const control::ControllerOutput& output) -> double
{
  double most = 0.0;
  for (const auto& input : output.predicted_inputs) { most = std::max(most, -input.acceleration); }
  return most;
}

auto most_drive(const control::ControllerOutput& output) -> double
{
  double most = 0.0;
  for (const auto& input : output.predicted_inputs) { most = std::max(most, input.acceleration); }
  return most;
}
}// namespace

TEST_CASE("MPC on ice steers no faster than the yaw acceleration that its front axle's grip carries",
  "[mpc][grip][axle_grip]")
{
  constexpr double speed = 6.0;
  AckermannMpc controller{ control::AckermannModel{}, axle_grip_config(ice_grip) };
  const auto request =
    request_for({ .speed = speed }, heading_reference(std::numbers::pi / 2.0, speed, controller.horizon_steps()));

  const auto output = controller.compute(request);

  // The front axle carries the force that turns the body about the rear axle: (b² + k²)·ṙ / L, with ṙ ≈ v·δ̇ / L near
  // straight ahead. b is the distance from the rear axle to the center of mass. Its grip is its half of the load.
  REQUIRE(control::is_usable(output.diagnostics.status));
  const control::Chassis chassis;
  const double b = 1.35;
  const double radius_squared = b * b + control::yaw_inertia(chassis) / 1500.0;
  const double wheelbase = 2.7;
  const double front_budget = 0.9 * ice_grip * 0.5;
  const double steering_rate_budget = front_budget * wheelbase * wheelbase / (radius_squared * speed);
  CHECK(first_steering_rate(output, request) <= steering_rate_budget + 0.02);
  CHECK(first_steering_rate(output, request) > 0.5 * steering_rate_budget);
  CHECK(steering_rate_budget < 0.7);
}

TEST_CASE("MPC on dry ground steers at the rate its steering actuator allows", "[mpc][grip][axle_grip]")
{
  constexpr double speed = 6.0;
  AckermannMpc controller{ control::AckermannModel{}, axle_grip_config(8.8) };
  const auto request =
    request_for({ .speed = speed }, heading_reference(std::numbers::pi / 2.0, speed, controller.horizon_steps()));

  const auto output = controller.compute(request);

  REQUIRE(control::is_usable(output.diagnostics.status));
  CHECK(first_steering_rate(output, request) >= 0.95 * 0.7);
  CHECK(first_steering_rate(output, request) <= 0.7 + 1e-6);
}

TEST_CASE("MPC on ice brakes within the front axle's share of the grip, as its brake balance loads the front axle most",
  "[mpc][grip][axle_grip]")
{
  // The share of each axle follows the sign of the planned drive, so the plan settles over a few iterations.
  auto config = axle_grip_config(ice_grip);
  config.sqp_iterations = 3;
  AckermannMpc controller{ control::AckermannModel{}, config };

  const auto output = controller.compute(request_for({ .speed = 6.0 }, heading_reference(0.0, 0.0, controller.horizon_steps())));

  // The front axle takes 0.6 of the braking d. Its grip is the margin times μ times its load, (b + h·d/g) / L per unit
  // mass, at the corner of the friction polygon straight ahead.
  REQUIRE(control::is_usable(output.diagnostics.status));
  const double limit = 0.9 * ice_grip;
  const double b = 1.35;
  const double h = 0.6;
  const double wheelbase = 2.7;
  const double front_limited =
    (limit * b / wheelbase) / (0.6 - limit * h / (control::standard_gravity * wheelbase));
  CHECK(most_braking(output) == Approx(front_limited).margin(0.02));
  CHECK(most_braking(output) < 0.95 * limit);
}

TEST_CASE("MPC with a locked center differential drives straight ahead with the whole of its grip margin",
  "[mpc][grip][axle_grip]")
{
  // The locked differential shares the drive by the axle loads, also as the load moves to the rear axle. Thus both
  // axles reach their grip together.
  auto config = axle_grip_config(2.0);
  config.longitudinal.max_acceleration = 5.0;
  config.sqp_iterations = 3;
  AckermannMpc controller{ control::AckermannModel{}, config };

  const auto output =
    controller.compute(request_for({ .speed = 5.0 }, heading_reference(0.0, 15.0, controller.horizon_steps())));

  REQUIRE(control::is_usable(output.diagnostics.status));
  CHECK(most_drive(output) == Approx(1.8).margin(0.03));
}

TEST_CASE("MPC with front-wheel drive drives straight ahead within the front axle's grip", "[mpc][grip][axle_grip]")
{
  // All the drive d goes to the front axle, whose load falls to (b − h·d/g) / L as the load moves to the rear.
  auto config = axle_grip_config(2.0);
  config.longitudinal.max_acceleration = 5.0;
  config.axle_grip->drivetrain.driven_axles = control::DrivenAxles::front;
  AckermannMpc controller{ control::AckermannModel{}, config };

  const auto output =
    controller.compute(request_for({ .speed = 5.0 }, heading_reference(0.0, 15.0, controller.horizon_steps())));

  REQUIRE(control::is_usable(output.diagnostics.status));
  const double limit = 0.9 * 2.0;
  const double front_limited = (limit * 1.35 / 2.7) / (1.0 + limit * 0.6 / (control::standard_gravity * 2.7));
  CHECK(most_drive(output) == Approx(front_limited).margin(0.03));
}

namespace {
using TerrainSkidSteerMpc = control::MpcController<control::TerrainAwareModel<control::SkidSteerModel>>;

// The controller's copy of a skid-steer on two sides 1.2 m apart with 1.2 m patches.
auto side_layout() -> control::SideGripLayout
{
  return { .chassis = { .center_of_mass = control::pose_at(0.0, 0.0, 0.45),
             .inertia = Eigen::Vector3d{ 90.0, 146.0, 200.0 }.asDiagonal(),
             .imu = control::pose_at(0.3, 0.0, 0.7) },
    .sides = {},
    .mass = 600.0,
    .cornering_stiffness = 18.0 };
}

auto side_grip_config(double grip) -> control::MpcConfig
{
  control::MpcConfig config;
  config.longitudinal = { .max_acceleration = 4.0, .max_deceleration = 4.0, .max_speed = 4.0 };
  config.weights.turn = 0.5;
  config.weights.turn_rate = 0.5;
  config.grip = { .nominal = grip };
  config.grip_margin = 0.9;
  config.side_grip = side_layout();
  return config;
}

// Mud under the skid-steer: μ about 0.4, and a rolling resistance of 0.34 that takes 3.3 m/s² to hold speed.
constexpr double mud_rolling_resistance = 0.34;

auto mud_model() -> control::TerrainAwareModel<control::SkidSteerModel>
{
  return { .kinematics = {},
    .terrain = {},
    .body = { .mass = 600.0, .rolling_resistance = mud_rolling_resistance, .drag_area = 0.0, .traction_coefficient = 0.405 },
    .grade_trend = {} };
}
}// namespace

TEST_CASE("MPC of a skid-steer that understeers on mud learns the grip that its outer side uses, not its lateral "
          "acceleration",
  "[mpc][grip][side_grip]")
{
  // The sides yaw the body at 0.3 rad/s of the 0.8 rad/s that they ask for: the outer side is at its grip. It passes
  // its share of the drive that holds speed and works against the scrub of the inner side.
  TerrainSkidSteerMpc controller{ mud_model(), side_grip_config(0.9 * control::standard_gravity) };
  const double hold = mud_rolling_resistance * control::standard_gravity;
  const double speed = 2.0;
  const double yaw_rate = 0.3;
  auto request = request_for({ .speed = speed }, straight_reference(speed, controller.horizon_steps(), controller.step_dt()));
  request.previous_command = { .acceleration = hold, .turn = 0.8 };
  request.measured_turn = control::Reading{ .value = 0.8 };
  request.imu = control::ImuReading{ .lateral_acceleration = speed * yaw_rate, .yaw_rate = yaw_rate };

  controller.compute(request);

  const double outer_side_grip = control::grip_at_side_limit(side_layout(), { hold, speed * yaw_rate }, { .speed = speed, .yaw_rate = yaw_rate });
  CHECK(outer_side_grip > 1.2 * std::hypot(hold, speed * yaw_rate));
  CHECK(controller.grip() == Approx(outer_side_grip).epsilon(0.02));
}

TEST_CASE("MPC of a skid-steer in a yaw reversal on ice learns the grip that its sides use to yaw the body, not the "
          "small force of its path",
  "[mpc][grip][side_grip]")
{
  // The sides ask for -0.083 rad/s. The body still turns at -0.042 rad/s and yaws up at -1.2 rad/s², which is all
  // that the grip of the sides gives. The path still curves the old way.
  SkidSteerMpc controller{ control::SkidSteerModel{}, side_grip_config(0.9 * control::standard_gravity) };
  const double speed = 3.7;
  const double gyro = -0.042;
  const double yaw_acceleration = -1.2;
  const double lateral = 0.06;
  auto request = request_for({ .speed = speed }, straight_reference(speed, controller.horizon_steps(), controller.step_dt()));
  request.previous_command = { .acceleration = 0.0, .turn = -0.083 };
  request.measured_turn = control::Reading{ .value = -0.083 };
  request.imu = control::ImuReading{ .lateral_acceleration = lateral, .yaw_rate = gyro, .yaw_acceleration = yaw_acceleration };

  controller.compute(request);

  const double side_grip = control::grip_at_side_limit(
    side_layout(), { 0.0, lateral }, { .speed = speed, .yaw_rate = gyro, .yaw_acceleration = yaw_acceleration });
  CHECK(side_grip > 3.0 * std::abs(lateral));
  CHECK(controller.grip() == Approx(side_grip).epsilon(0.02));
}

namespace {
// A skid-steer that reads the slip of its sides against a drive sensor. A side slips as a fraction of its own speed.
auto side_slip_config() -> control::MpcConfig
{
  auto config = side_grip_config(0.9 * control::standard_gravity);
  config.speed_driven = true;
  config.grip.tire_stiffness = 13.5;
  config.slip_ratio_tolerance = 0.0005;
  config.slip_reference_floor = 0.0;
  config.slip_min_speed = 0.1;
  return config;
}

// The side speed at which a side at `speed` passes `drive` and uses `used` of its grip: the brush slip ratio
// (side − ground) / side.
auto side_speed_for(double speed, double drive, double used) -> double
{
  const double excess = 3.0 * (1.0 - std::cbrt(1.0 - used)) / used;
  const double ratio = excess * drive / (control::standard_gravity * 13.5);
  return speed / (1.0 - ratio);
}
}// namespace

TEST_CASE("MPC of a skid-steer at a crawl reads the slip of its sides as a fraction of the side speed",
  "[mpc][grip][side_grip]")
{
  // At 0.5 m/s the sides pass 1.5 m/s² at 3/4 of a grip of 2.0 m/s².
  SkidSteerMpc controller{ control::SkidSteerModel{}, side_slip_config() };
  const double speed = 0.5;
  const double drive = 1.5;
  auto request = request_for({ .speed = speed }, straight_reference(speed, controller.horizon_steps(), controller.step_dt()));
  request.previous_command = { .acceleration = drive, .turn = 0.0 };
  request.wheel_speed = control::Reading{ .value = side_speed_for(speed, drive, 0.75) };
  request.drive = control::DriveMeasurement{ .value = drive, .tolerance = 0.05 };
  request.imu = control::ImuReading{ .longitudinal_acceleration = drive };

  controller.compute(request);

  CHECK(controller.grip() == Approx(2.0).epsilon(0.1));
}

TEST_CASE("MPC of a skid-steer at rest reads no grip from the slip of its sides, which grip with no slip until they "
          "slide",
  "[mpc][grip][side_grip]")
{
  auto config = side_slip_config();
  config.grip.initial = 1.5;
  SkidSteerMpc controller{ control::SkidSteerModel{}, config };
  // The body creeps 0.1 mm/s past the stopped sides, as at the start of a launch.
  auto request = request_for({ .speed = 1e-4 }, straight_reference(0.0, controller.horizon_steps(), controller.step_dt()));
  request.previous_command = { .acceleration = -0.6, .turn = 0.0 };
  request.wheel_speed = control::Reading{ .value = 0.0 };
  request.drive = control::DriveMeasurement{ .value = -0.6, .tolerance = 0.05 };
  request.imu = control::ImuReading{};

  controller.compute(request);

  CHECK(controller.grip() == Approx(1.5));
}

namespace {
// A skid-steer at rest whose side motors push against each other, as a speed drive does when it holds a small turn
// against the scrub of the ground. Static friction holds the sides. The body neither moves nor turns.
auto request_at_rest_with_opposed_sides(const SkidSteerMpc& controller) -> control::ControlRequest
{
  const control::SideDrives drives{ .left = -1.5, .right = 1.5 };
  auto request =
    request_for({ .speed = 0.005 }, straight_reference(0.0, controller.horizon_steps(), controller.step_dt()));
  request.previous_command = { .acceleration = 0.0, .turn = 0.0002 };
  request.measured_turn = control::Reading{ .value = 0.0002 };
  request.wheel_speed = control::Reading{ .value = 0.005 };
  request.drive =
    control::DriveMeasurement{ .value = drives.left + drives.right, .tolerance = 0.05, .sides = drives };
  request.imu = control::ImuReading{};
  return request;
}
}// namespace

TEST_CASE("MPC of a skid-steer at rest reads no grip from forces on the sides that static friction holds",
  "[mpc][grip][side_grip]")
{
  auto config = side_slip_config();
  config.grip.initial = 1.5;
  SkidSteerMpc controller{ control::SkidSteerModel{}, config };

  for (int cycle = 0; cycle < 20; ++cycle) { controller.compute(request_at_rest_with_opposed_sides(controller)); }

  CHECK(controller.grip() == Approx(1.5));
}

TEST_CASE("MPC of a skid-steer at rest raises its caution with time while static friction holds its sides",
  "[mpc][grip][side_grip]")
{
  auto config = side_slip_config();
  config.grip.initial = 1.5;
  config.grip.caution_rate = 0.5;
  SkidSteerMpc controller{ control::SkidSteerModel{}, config };

  constexpr int cycles = 20;
  for (int cycle = 0; cycle < cycles; ++cycle) { controller.compute(request_at_rest_with_opposed_sides(controller)); }

  CHECK(controller.grip() == Approx(1.5 + 0.5 * cycles * 0.05));
}

TEST_CASE("MPC of a skid-steer whose sides spin under a body at rest learns the grip from the acceleration",
  "[mpc][grip][side_grip]")
{
  SkidSteerMpc controller{ control::SkidSteerModel{}, side_slip_config() };
  auto request = request_for({ .speed = 0.0 }, straight_reference(0.0, controller.horizon_steps(), controller.step_dt()));
  request.previous_command = { .acceleration = 2.0, .turn = 0.0 };
  request.wheel_speed = control::Reading{ .value = 0.6 };
  request.imu = control::ImuReading{ .longitudinal_acceleration = 0.3 };

  controller.compute(request);

  CHECK(controller.grip() == Approx(0.3).epsilon(0.05));
}

TEST_CASE("MPC of a skid-steer with a torque sensor on each side motor learns the grip from the forces of the halves "
          "of the side patches",
  "[mpc][grip][side_grip]")
{
  // The sides yaw the body at 0.3 rad/s of the 0.8 rad/s that they ask for: they are at their grip. The motors show
  // how hard each side works: the outer side drives against the scrub, the inner side brakes against it.
  auto config = side_grip_config(0.9 * control::standard_gravity);
  config.speed_driven = true;
  SkidSteerMpc controller{ control::SkidSteerModel{}, config };
  const double speed = 1.0;
  const double yaw_rate = 0.3;
  const control::SideDrives drives{ .left = -0.3, .right = 0.9 };
  auto request = request_for({ .speed = speed }, straight_reference(speed, controller.horizon_steps(), controller.step_dt()));
  request.previous_command = { .acceleration = 0.6, .turn = 0.8 };
  request.measured_turn = control::Reading{ .value = 0.8 };
  request.drive = control::DriveMeasurement{ .value = drives.left + drives.right, .tolerance = 0.05, .sides = drives };
  request.imu = control::ImuReading{ .longitudinal_acceleration = 0.0, .lateral_acceleration = speed * yaw_rate, .yaw_rate = yaw_rate };

  controller.compute(request);

  const double halves = control::hardest_half_force(side_layout(),
    { .drives = drives, .lateral = speed * yaw_rate, .yaw_rate = yaw_rate })
                          .norm();
  CHECK(controller.grip() == Approx(halves).epsilon(0.02));
}

TEST_CASE("MPC of a skid-steer whose sides spin on ice learns the grip from the acceleration, which the speed-driven "
          "sides can push past the commanded drive",
  "[mpc][grip]")
{
  // The drive holds the side speed ahead of the ground speed after the command drops, so the sides keep pushing.
  auto config = side_grip_config(0.9 * control::standard_gravity);
  config.speed_driven = true;
  SkidSteerMpc controller{ control::SkidSteerModel{}, config };
  auto request = request_for({ .speed = 1.4 }, straight_reference(1.4, controller.horizon_steps(), controller.step_dt()));
  request.previous_command = { .acceleration = 0.1, .turn = 0.0 };
  request.wheel_speed = control::Reading{ .value = 1.9 };
  request.imu = control::ImuReading{ .longitudinal_acceleration = 1.0 };

  controller.compute(request);

  CHECK(controller.grip() == Approx(1.0).epsilon(0.05));
}

TEST_CASE("MPC of speed-driven sides learns the road load from the drive that its sensor reads, while the speed "
          "follows the plan",
  "[mpc][disturbance]")
{
  // Mud takes 3.3 m/s² to hold speed, and the model knows only the dry rolling resistance. The sides hold the planned
  // speed, so the speed shows no load. The drive sensor reads the force that the sides pass.
  auto config = side_grip_config(0.4 * control::standard_gravity);
  config.speed_driven = true;
  const control::VehicleBody dry{ .mass = 600.0, .rolling_resistance = 0.06, .drag_area = 0.0, .traction_coefficient = 0.9 };
  TerrainSkidSteerMpc controller{ { .kinematics = {}, .terrain = {}, .body = dry, .grade_trend = {} }, config };
  const double hold = mud_rolling_resistance * control::standard_gravity;
  const double speed = 2.0;
  auto request = request_for({ .speed = speed }, straight_reference(speed, controller.horizon_steps(), controller.step_dt()));
  request.drive = control::DriveMeasurement{ .value = hold, .tolerance = 0.05 };
  request.imu = control::ImuReading{};

  for (int cycle = 0; cycle < 100; ++cycle) {
    request.previous_command = controller.compute(request).command;
  }

  CHECK(controller.disturbance() == Approx(hold - 0.06 * control::standard_gravity).epsilon(0.05));
}

namespace {
auto turn_response_mpc() -> SkidSteerMpc
{
  auto controller = make_skid_steer_mpc();
  auto config = controller.config();
  config.turn_response = { .time_constant = 0.5, .min_yaw_rate = 0.05, .least_response = 0.1 };
  controller.set_config(config);
  return controller;
}

// Cycles in which the sides command `commanded` yaw rate and the gyro reads `measured`.
void teach_turn_response(SkidSteerMpc& controller, double commanded, double measured)
{
  auto request = request_for({ .speed = 2.0 }, straight_reference(2.0, controller.horizon_steps(), controller.step_dt()));
  request.previous_command = { .acceleration = 0.0, .turn = commanded };
  request.measured_turn = control::Reading{ .value = commanded };
  request.imu = control::ImuReading{ .yaw_rate = measured };
  for (int cycle = 0; cycle < 100; ++cycle) { controller.compute(request); }
}
}// namespace

TEST_CASE("MPC of a skid-steer learns the fraction of the commanded yaw rate that the body turns", "[mpc][turn_response]")
{
  auto controller = turn_response_mpc();

  teach_turn_response(controller, 0.8, 0.24);

  CHECK(controller.turn_response() == Approx(0.3).margin(0.02));
}

namespace {
// [rad] The heading error after `seconds` toward a heading of 0.5 rad, for a body that yaws at 0.3 of the commanded yaw
// rate.
auto heading_error_with_weak_turn(SkidSteerMpc& controller, double seconds) -> double
{
  constexpr double response = 0.3;
  constexpr double heading = 0.5;
  constexpr double dt = 0.05;
  control::VehicleState state{ .speed = 2.0 };
  control::ControlInput command{};
  for (double t = 0.0; t < seconds; t += dt) {
    auto request = request_for(state, heading_reference(heading, 2.0, controller.horizon_steps()));
    request.previous_command = command;
    request.measured_turn = control::Reading{ .value = command.turn };
    request.imu = control::ImuReading{ .yaw_rate = response * command.turn };
    command = controller.compute(request).command;
    state.yaw += response * command.turn * dt;
  }
  return std::abs(heading - state.yaw);
}
}// namespace

TEST_CASE("MPC of a skid-steer whose body turns at a fraction of the command reaches a heading sooner when it learns "
          "that fraction",
  "[mpc][turn_response]")
{
  auto learning = turn_response_mpc();
  auto not_learning = make_skid_steer_mpc();

  CHECK(heading_error_with_weak_turn(learning, 2.0) < 0.5 * heading_error_with_weak_turn(not_learning, 2.0));
}

namespace {
// One control cycle at 3 m/s, driving 2.4 m/s² straight ahead with wheels that slip as tires on 7 m/s² of grip. The
// steering unwinds: the body slows its yaw at `yaw_acceleration`, a force that the steered axle supplies.
auto grip_after_slip_while_yaw_slows(control::DrivenAxles driven_axles, double yaw_acceleration) -> double
{
  auto config = control::MpcConfig{};
  config.grip.nominal = 8.8;
  config.grip.tire_stiffness = slip_test_stiffness;
  config.grip.slip_min_drive = 0.2;
  config.slip_ratio_tolerance = 0.0005;
  config.axle_grip = control::AxleGripLayout{};
  config.axle_grip->drivetrain.driven_axles = driven_axles;
  AckermannMpc controller{ control::AckermannModel{}, config };
  constexpr double dry = 7.0;
  constexpr double drive = 2.4;
  const double slip_ratio =
    (1.0 - std::cbrt(1.0 - drive / dry)) * 3.0 * dry / (control::standard_gravity * slip_test_stiffness);
  const control::VehicleState state{ .speed = 3.0 };
  auto request = request_for(state, heading_reference(state.yaw, 10.0, controller.horizon_steps()));
  request.previous_command = { .acceleration = drive, .turn = 0.0 };
  request.measured_turn = control::Reading{ .value = 0.0 };
  request.wheel_speed = control::Reading{ .value = state.speed / (1.0 - slip_ratio) };
  request.drive = control::DriveMeasurement{ .value = drive, .tolerance = 0.0 };
  request.imu = control::ImuReading{ .longitudinal_acceleration = drive,
    .lateral_acceleration = 0.0,
    .yaw_rate = 0.0,
    .yaw_acceleration = yaw_acceleration };

  controller.compute(request);

  return controller.grip();
}
}// namespace

TEST_CASE("MPC reads no grip from the wheel slip while the steered axle, which the wheel speed includes, corners harder "
          "than it drives",
  "[mpc][grip]")
{
  // A tire that slides sideways does not roll along its heading, so its wheel speed shows a slip that is not there.
  CHECK(grip_after_slip_while_yaw_slows(control::DrivenAxles::all, -4.0) == Approx(8.8));
  CHECK(grip_after_slip_while_yaw_slows(control::DrivenAxles::front, -4.0) == Approx(8.8));
}

TEST_CASE("MPC reads the grip from the wheel slip of an unsteered driven axle while the steered axle corners",
  "[mpc][grip]")
{
  CHECK(grip_after_slip_while_yaw_slows(control::DrivenAxles::rear, -4.0) == Approx(7.0).epsilon(0.02));
}

TEST_CASE("MPC reads the grip from the wheel slip while the steered axle drives harder than it corners", "[mpc][grip]")
{
  CHECK(grip_after_slip_while_yaw_slows(control::DrivenAxles::all, -0.1) == Approx(7.0).epsilon(0.02));
}

namespace {
auto hold_reference(int steps) -> control::ReferenceTrajectory
{
  return control::make_hold_reference({ .x = 2.0, .y = 1.0, .yaw = 0.3 }, 0.3, steps);
}
}// namespace

TEST_CASE("MPC answers a hold reference with the full service brake and keeps the steering", "[mpc][hold]")
{
  auto controller = make_ackermann_mpc();
  auto request = request_for({ .x = 2.0, .y = 1.0, .yaw = 0.3 }, hold_reference(controller.horizon_steps()));
  request.previous_command = { .acceleration = -1.0, .turn = 0.1 };

  const auto output = controller.compute(request);

  CHECK(output.command.acceleration == Approx(-controller.config().longitudinal.max_deceleration));
  CHECK(output.command.turn == Approx(0.1));
}

TEST_CASE("MPC answers a hold reference with a plan whose speed falls to rest at the full service brake", "[mpc][hold]")
{
  auto controller = make_skid_steer_mpc();
  auto request =
    request_for({ .x = 2.0, .y = 1.0, .yaw = 0.3, .speed = 0.08 }, hold_reference(controller.horizon_steps()));

  const auto output = controller.compute(request);

  const auto& states = output.predicted_states;
  REQUIRE(states.size() >= 2);
  CHECK(states.front().speed == Approx(0.08));
  CHECK(states[1].speed == Approx(0.0));
  CHECK(states.back().speed == Approx(0.0));
}

TEST_CASE("MPC answers a hold reference for a skid-steer with the full service brake and no turn", "[mpc][hold]")
{
  auto controller = make_skid_steer_mpc();
  auto request = request_for({ .x = 2.0, .y = 1.0, .yaw = 0.3 }, hold_reference(controller.horizon_steps()));
  request.previous_command = { .acceleration = 0.0, .turn = 0.4 };

  const auto output = controller.compute(request);

  CHECK(output.command.acceleration == Approx(-controller.config().longitudinal.max_deceleration));
  CHECK(output.command.turn == Approx(0.0));
}

TEST_CASE("MPC counts the slip of one estimate once, however many cycles use it", "[mpc][grip]")
{
  // The estimate is new every fourth cycle, as from a receiver that loses fixes. It states a speed deviation of
  // 0.04 m/s, and each fix reads 0.03 m/s slow: within its noise for the fixes of three seconds. The wheels roll
  // without slip. Counted once per cycle, each fix would count four times, and the noise would seem four times
  // smaller.
  auto config = control::MpcConfig{};
  config.grip.nominal = 8.8;
  config.grip.tire_stiffness = slip_test_stiffness;
  config.grip.slip_min_drive = 0.2;
  config.slip_ratio_tolerance = 0.0005;
  AckermannMpc controller{ control::AckermannModel{}, config };
  constexpr double dt = 0.05;
  constexpr double acceleration = 1.5;
  constexpr double speed_deviation = 0.04;
  // Slowly, below the reference floor of the slip ratio, so the ratio is the speed difference.
  const auto speed_at = [](double time) { return 0.8 + 0.05 * time; };
  for (int cycle = 0; cycle < 60; ++cycle) {
    const double time = dt * cycle;
    const int fix = cycle / 4;
    const double fix_time = dt * 4 * fix;
    constexpr double error = -0.03;
    const control::VehicleState estimated{ .speed = speed_at(fix_time) + error };
    auto request = request_for(estimated, heading_reference(0.0, 10.0, controller.horizon_steps()));
    request.estimate.valid_at = fix_time;
    request.estimate.speed_variance = speed_deviation * speed_deviation;
    request.time = time;
    request.previous_command = { .acceleration = acceleration, .turn = 0.0 };
    request.measured_turn = control::Reading{ .value = 0.0, .measured_at = time };
    request.wheel_speed = control::Reading{ .value = speed_at(time), .measured_at = time };
    request.drive = control::DriveMeasurement{ .value = acceleration, .tolerance = 0.05, .measured_at = time };
    request.imu = control::ImuReading{ .longitudinal_acceleration = acceleration, .lateral_acceleration = 0.0, .yaw_rate = 0.0 };
    controller.compute(request);
  }

  CHECK(controller.grip() > 6.0);
}

