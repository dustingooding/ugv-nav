#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <numbers>
#include <utility>
#include <vector>

#include "control/ground_estimator.hpp"
#include "control/mpc_controller.hpp"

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

  CHECK(control::is_usable(output.diagnostics));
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

  CHECK(control::is_usable(output.diagnostics));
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

TEST_CASE("MPC with a ground estimator holds a commanded speed against a road load that the model does not have",
  "[mpc][disturbance]")
{
  auto controller = make_ackermann_mpc();
  control::GroundEstimator<control::AckermannModel> estimator{ control::AckermannModel{}, {} };
  constexpr double unmodeled_load = 1.0;// for example mud, payload or headwind. The bicycle model predicts none of it.
  constexpr double dt = 0.05;
  control::VehicleState state{ .speed = 2.0 };
  control::ControlInput command{};

  for (int cycle = 0; cycle < 200; ++cycle) {
    const auto estimate = control::exact_estimate(state, 0.0);
    estimator.update({ .elapsed = dt, .estimate = estimate }, command);
    const auto output = controller.compute({ .estimate = estimate,
      .reference = heading_reference(0.0, 2.0, controller.horizon_steps()),
      .previous_command = command,
      .elapsed = dt,
      .ground = estimator.estimate() });
    command = output.command;
    state.speed += (command.acceleration - unmodeled_load) * dt;
  }

  CHECK(state.speed == Approx(2.0).margin(0.05));
  CHECK(command.acceleration == Approx(unmodeled_load).margin(0.05));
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

TEST_CASE("MPC plans its cornering within the grip of the ground", "[mpc][grip]")
{
  auto controller = make_ackermann_mpc();
  auto request = request_for({ .speed = 6.0 }, heading_reference(std::numbers::pi / 2.0, 6.0, controller.horizon_steps()));
  request.ground.grip = 1.0;

  const auto output = controller.compute(request);

  REQUIRE(control::is_usable(output.diagnostics));
  CHECK(peak_predicted_lateral_acceleration(controller, output) <= 1.0 + 0.1);
}

TEST_CASE("MPC on a side slope keeps cornering plus the slope's pull within the grip", "[mpc][grip]")
{
  // 2 m/s² of grip. The slope pulls 1 m/s² to the right, so a left turn can use only the rest of the tire force.
  auto config = control::MpcConfig{};
  config.grip_margin = 1.0;
  AckermannMpc controller{ control::AckermannModel{}, config };
  auto request = request_for({ .speed = 6.0 }, heading_reference(std::numbers::pi / 2.0, 6.0, controller.horizon_steps()));
  request.ground.grip = 2.0;
  request.imu = control::ImuReading{ .lateral_gravity = -1.0 };

  const auto output = controller.compute(request);

  REQUIRE(control::is_usable(output.diagnostics));
  CHECK(peak_predicted_lateral_acceleration(controller, output) <= 2.0 - 1.0 + 0.1);
}

TEST_CASE("MPC drives straight ahead with the whole of its grip margin", "[mpc][grip]")
{
  // 2 m/s² of grip with a 0.9 margin: a climb or a hard launch can use 1.8 m/s² of drive.
  auto config = control::MpcConfig{};
  config.grip_margin = 0.9;
  config.longitudinal.max_acceleration = 5.0;
  AckermannMpc controller{ control::AckermannModel{}, config };

  auto request = request_for({ .speed = 5.0 }, heading_reference(0.0, 15.0, controller.horizon_steps()));
  request.ground.grip = 2.0;

  const auto output = controller.compute(request);

  REQUIRE(control::is_usable(output.diagnostics));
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
  config.grip_margin = 0.9;
  config.longitudinal.max_acceleration = 5.0;
  AckermannMpc controller{ control::AckermannModel{ .max_steering_angle = 1e-6 }, config };
  auto request = request_for({ .speed = 5.0 }, heading_reference(0.0, 15.0, controller.horizon_steps()));
  request.ground.grip = 2.0;
  request.imu = control::ImuReading{ .lateral_gravity = -0.3 };

  const auto output = controller.compute(request);

  REQUIRE(control::is_usable(output.diagnostics));
  double most_drive = 0.0;
  for (const auto& input : output.predicted_inputs) { most_drive = std::max(most_drive, input.acceleration); }
  CHECK(most_drive >= 0.98 * std::sqrt(1.8 * 1.8 - 0.3 * 0.3));
  CHECK(most_drive <= std::sqrt(1.8 * 1.8 - 0.3 * 0.3) + 0.03);
}

TEST_CASE("MPC on dry ground corners as hard as its steering allows", "[mpc][grip]")
{
  auto config = control::MpcConfig{};
  AckermannMpc controller{ control::AckermannModel{}, config };

  auto request = request_for({ .speed = 6.0 }, heading_reference(std::numbers::pi / 2.0, 6.0, controller.horizon_steps()));
  request.ground.grip = 8.8;

  const auto output = controller.compute(request);

  CHECK(peak_predicted_lateral_acceleration(controller, output) > 3.0);
}

namespace {
// Ice under the default Ackermann vehicle: μ = 0.9 × 0.12.
constexpr double ice_grip = 0.9 * 0.12 * control::standard_gravity;

// The controller's copy of the default Ackermann vehicle on two axles: the center of mass halfway between the axles,
// 0.6 m above the ground, and a yaw inertia of 2500 kg·m² for 1500 kg.
auto axle_grip_config() -> control::MpcConfig
{
  auto config = control::MpcConfig{};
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
  AckermannMpc controller{ control::AckermannModel{}, axle_grip_config() };
  auto request =
    request_for({ .speed = speed }, heading_reference(std::numbers::pi / 2.0, speed, controller.horizon_steps()));
  request.ground.grip = ice_grip;

  const auto output = controller.compute(request);

  // The front axle carries the force that turns the body about the rear axle: (b² + k²)·ṙ / L, with ṙ ≈ v·δ̇ / L near
  // straight ahead. b is the distance from the rear axle to the center of mass. Its grip is its half of the load.
  REQUIRE(control::is_usable(output.diagnostics));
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
  AckermannMpc controller{ control::AckermannModel{}, axle_grip_config() };
  auto request =
    request_for({ .speed = speed }, heading_reference(std::numbers::pi / 2.0, speed, controller.horizon_steps()));
  request.ground.grip = 8.8;

  const auto output = controller.compute(request);

  REQUIRE(control::is_usable(output.diagnostics));
  CHECK(first_steering_rate(output, request) >= 0.95 * 0.7);
  CHECK(first_steering_rate(output, request) <= 0.7 + 1e-6);
}

TEST_CASE("MPC on ice brakes within the front axle's share of the grip, as its brake balance loads the front axle most",
  "[mpc][grip][axle_grip]")
{
  // The share of each axle follows the sign of the planned drive, so the plan settles over a few iterations.
  auto config = axle_grip_config();
  config.sqp_iterations = 3;
  AckermannMpc controller{ control::AckermannModel{}, config };

  auto request = request_for({ .speed = 6.0 }, heading_reference(0.0, 0.0, controller.horizon_steps()));
  request.ground.grip = ice_grip;

  const auto output = controller.compute(request);

  // The front axle takes 0.6 of the braking d. Its grip is the margin times μ times its load, (b + h·d/g) / L per unit
  // mass, at the corner of the friction polygon straight ahead.
  REQUIRE(control::is_usable(output.diagnostics));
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
  auto config = axle_grip_config();
  config.longitudinal.max_acceleration = 5.0;
  config.sqp_iterations = 3;
  AckermannMpc controller{ control::AckermannModel{}, config };

  auto request = request_for({ .speed = 5.0 }, heading_reference(0.0, 15.0, controller.horizon_steps()));
  request.ground.grip = 2.0;

  const auto output = controller.compute(request);

  REQUIRE(control::is_usable(output.diagnostics));
  CHECK(most_drive(output) == Approx(1.8).margin(0.03));
}

TEST_CASE("MPC with front-wheel drive drives straight ahead within the front axle's grip", "[mpc][grip][axle_grip]")
{
  // All the drive d goes to the front axle, whose load falls to (b − h·d/g) / L as the load moves to the rear.
  auto config = axle_grip_config();
  config.longitudinal.max_acceleration = 5.0;
  config.axle_grip->drivetrain.driven_axles = control::DrivenAxles::front;
  AckermannMpc controller{ control::AckermannModel{}, config };

  auto request = request_for({ .speed = 5.0 }, heading_reference(0.0, 15.0, controller.horizon_steps()));
  request.ground.grip = 2.0;

  const auto output = controller.compute(request);

  REQUIRE(control::is_usable(output.diagnostics));
  const double limit = 0.9 * 2.0;
  const double front_limited = (limit * 1.35 / 2.7) / (1.0 + limit * 0.6 / (control::standard_gravity * 2.7));
  CHECK(most_drive(output) == Approx(front_limited).margin(0.03));
}

namespace {
// [rad] The heading error after `seconds` toward a heading of 0.5 rad, for a body that yaws at 0.3 of the commanded yaw
// rate, when the controller plans with `planned_response`.
auto heading_error_with_weak_turn(double planned_response, double seconds) -> double
{
  auto controller = make_skid_steer_mpc();
  constexpr double response = 0.3;
  constexpr double heading = 0.5;
  constexpr double dt = 0.05;
  control::VehicleState state{ .speed = 2.0 };
  control::ControlInput command{};
  for (double t = 0.0; t < seconds; t += dt) {
    auto request = request_for(state, heading_reference(heading, 2.0, controller.horizon_steps()));
    request.previous_command = command;
    request.ground.turn_response = planned_response;
    command = controller.compute(request).command;
    state.yaw += response * command.turn * dt;
  }
  return std::abs(heading - state.yaw);
}
}// namespace

TEST_CASE("MPC of a skid-steer whose body turns at a fraction of the command reaches a heading sooner when it plans "
          "with that fraction",
  "[mpc][turn_response]")
{
  CHECK(heading_error_with_weak_turn(0.3, 2.0) < 0.5 * heading_error_with_weak_turn(1.0, 2.0));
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

namespace {
constexpr double not_a_number = std::numeric_limits<double>::quiet_NaN();

auto healthy_request(const AckermannMpc& controller) -> control::ControlRequest
{
  return request_for({ .y = 0.5, .speed = 5.0 }, straight_reference(5.0, controller.horizon_steps(), controller.step_dt()));
}

// One request for each input that can lose its value.
auto requests_with_a_lost_value(const control::ControlRequest& healthy) -> std::vector<control::ControlRequest>
{
  std::vector<control::ControlRequest> requests(8, healthy);
  requests[0].estimate.state.x = not_a_number;
  requests[1].estimate.state.y = not_a_number;
  requests[2].estimate.state.yaw = not_a_number;
  requests[3].estimate.state.speed = not_a_number;
  requests[4].reference.points[5].curvature = not_a_number;
  requests[5].reference.points[5].speed = not_a_number;
  requests[6].ground.resistance = not_a_number;
  requests[7].ground.turn_response = not_a_number;
  return requests;
}
}// namespace

TEST_CASE("MPC brakes when an input is not a number, and reports that it has no solution", "[mpc][non_finite]")
{
  for (const auto& request : requests_with_a_lost_value(healthy_request(make_ackermann_mpc()))) {
    auto controller = make_ackermann_mpc();
    REQUIRE(control::is_usable(controller.compute(healthy_request(controller)).diagnostics));

    const auto output = controller.compute(request);

    CHECK_FALSE(control::is_usable(output.diagnostics));
    CHECK(output.command.acceleration < 0.0);
    CHECK(control::is_finite(output.command));
  }
}

TEST_CASE("MPC gives the drive no plan with a state that is not a number", "[mpc][non_finite]")
{
  for (const auto& request : requests_with_a_lost_value(healthy_request(make_ackermann_mpc()))) {
    auto controller = make_ackermann_mpc();

    const auto output = controller.compute(request);

    CHECK(std::ranges::all_of(output.predicted_states, [](const auto& state) { return control::is_finite(state); }));
  }
}

TEST_CASE("MPC solves the cycle after an input that is not a number", "[mpc][non_finite]")
{
  for (const auto& request : requests_with_a_lost_value(healthy_request(make_ackermann_mpc()))) {
    auto controller = make_ackermann_mpc();
    auto next = healthy_request(controller);
    next.previous_command = controller.compute(request).command;

    const auto output = controller.compute(next);

    CHECK(control::is_usable(output.diagnostics));
    CHECK(control::is_finite(output.command));
  }
}

TEST_CASE("MPC does not carry on a previous command that is not a number", "[mpc][non_finite]")
{
  auto controller = make_ackermann_mpc();
  auto drive = healthy_request(controller);
  drive.previous_command = { .acceleration = not_a_number, .turn = not_a_number };
  auto hold = drive;
  hold.reference = hold_reference(controller.horizon_steps());

  CHECK(control::is_finite(controller.compute(drive).command));
  CHECK(control::is_finite(controller.compute(hold).command));
}

TEST_CASE("MPC in reverse keeps the settings of the body, and uses them in the travel frame", "[mpc][reverse]")
{
  auto controller = make_ackermann_mpc();
  control::MpcConfig config;
  config.longitudinal.max_speed = 20.0;
  config.longitudinal.max_reverse_speed = 1.5;
  config.axle_grip = control::AxleGripLayout{};

  controller.set_travel_direction(control::TravelDirection::reverse);
  controller.set_config(config);
  CHECK(controller.config().longitudinal.max_speed == 1.5);
  CHECK(control::wheelbase(controller.config().axle_grip->axles) < 0.0);

  controller.set_travel_direction(control::TravelDirection::forward);
  CHECK(controller.config().longitudinal == config.longitudinal);
  CHECK(*controller.config().axle_grip == *config.axle_grip);
}

TEST_CASE("MPC in reverse brakes a vehicle that gravity pulls past its speed in reverse", "[mpc][reverse]")
{
  auto controller = make_ackermann_mpc();
  auto config = controller.config();
  config.longitudinal.max_reverse_speed = 1.5;
  controller.set_config(config);
  controller.set_travel_direction(control::TravelDirection::reverse);

  const auto output = controller.compute(
    request_for({ .speed = 2.5 }, straight_reference(1.5, controller.horizon_steps(), controller.step_dt())));

  CHECK(output.command.acceleration < -0.3);
}
