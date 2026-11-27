#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <numbers>
#include <utility>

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
  return SkidSteerMpc{ control::SkidSteerModel{ .track_width = 1.2, .max_track_speed = 4.0 }, config };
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
  return control::ControlRequest{ .state = state, .reference = std::move(reference), .previous_command = {}, .elapsed = 0.05 };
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

TEST_CASE("Skid-steer MPC trades speed for yaw rate to keep track speeds within limits", "[mpc]")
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
    CHECK(std::abs(speed + differential) <= model.max_track_speed + tolerance);
    CHECK(std::abs(speed - differential) <= model.max_track_speed + tolerance);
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
