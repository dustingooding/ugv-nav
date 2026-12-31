#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <optional>
#include <vector>

#include "allocation_count.hpp"
#include "control/mpc_controller.hpp"
#include "control/terrain_aware_model.hpp"
#include "sparse_mpc_reference.hpp"

// The plan of the MPC against that of the sparse reference: the same problem with the states as variables, solved by OSQP
// with a tight tolerance.

namespace {
struct Drive
{
  control::VehicleState start{};
  double heading{};
  double speed{};
  std::optional<double> grip{};
  double resistance{};
  double lateral_gravity{};
  double turn_response{ 1.0 };
  control::TrackingMode tracking{ control::TrackingMode::heading_speed };
  double control_period{ 0.05 };
};

// Points along the x axis for a position reference, or a constant heading and speed.
auto reference_of(const Drive& drive, double time, const control::MpcConfig& config) -> control::ReferenceTrajectory
{
  control::ReferenceTrajectory reference{ .points = {}, .tracking = drive.tracking };
  for (int k = 0; k <= config.horizon_steps; ++k) {
    const double x = drive.start.x + drive.speed * (time + config.step_dt * k);
    const double curvature = drive.tracking == control::TrackingMode::position ? 0.05 * std::sin(0.3 * x) : 0.0;
    reference.points.push_back({ .x = x, .y = 0.0, .yaw = drive.heading, .speed = drive.speed, .curvature = curvature });
  }
  return reference;
}

struct Comparison
{
  double largest_difference{};// between the inputs of the two plans, over all steps and cycles
  double largest_slack{};// above zero, a plan broke a soft limit
};

// Drives with the MPC, and compares the plan of each cycle with the reference from the same start.
template<typename Model>
auto compare_plans(const Model& model, control::MpcConfig config, const Drive& drive, int cycles = 25) -> Comparison
{
  config.solver.max_iterations = 10000;
  control::MpcController<Model> controller{ model, config };
  control::VehicleState state = drive.start;
  control::ControlInput command{};
  std::vector<control::ControlInput> previous_plan;
  Comparison comparison;
  for (int cycle = 0; cycle < cycles; ++cycle) {
    const double time = cycle * drive.control_period;
    const control::ControlRequest request{ .estimate = control::exact_estimate(state, time),
      .reference = reference_of(drive, time, config),
      .previous_command = command,
      .elapsed = drive.control_period,
      .time = time,
      .imu = control::ImuReading{ .lateral_gravity = drive.lateral_gravity },
      .ground = { .grip = drive.grip, .resistance = drive.resistance, .turn_response = drive.turn_response } };

    const auto expected = reference::sparse_plan(model, config, request, previous_plan);
    const auto output = controller.compute(request);

    REQUIRE(expected.solved);
    REQUIRE(output.diagnostics.status == control::QpStatus::solved);
    REQUIRE(output.predicted_inputs.size() == expected.inputs.size());
    for (std::size_t k = 0; k < expected.inputs.size(); ++k) {
      comparison.largest_difference = std::max({ comparison.largest_difference,
        std::abs(output.predicted_inputs[k].acceleration - expected.inputs[k].acceleration),
        std::abs(output.predicted_inputs[k].turn - expected.inputs[k].turn) });
    }
    comparison.largest_slack = std::max(comparison.largest_slack, expected.largest_slack);

    previous_plan = output.predicted_inputs;
    command = output.command;
    state = control::step(model, state, command, drive.control_period);
  }
  return comparison;
}

constexpr double same_plan = 1e-4;// [m/s², rad] the accuracy of the reference where limits break; elsewhere the plans agree to 1e-5
constexpr double broken_limit = 1e-3;
constexpr double quarter_turn = std::numbers::pi / 2.0;

auto two_axles() -> control::MpcConfig
{
  control::MpcConfig config;
  config.axle_grip = control::AxleGripLayout{};
  return config;
}

auto skid_steer() -> control::SkidSteerModel { return { .track_width = 1.2, .max_side_speed = 4.0 }; }

auto skid_steer_config() -> control::MpcConfig
{
  control::MpcConfig config;
  config.longitudinal = { .max_acceleration = 1.5, .max_deceleration = 3.0, .max_speed = 4.0 };
  config.weights.turn = 0.5;
  config.weights.turn_rate = 0.5;
  return config;
}
}// namespace

TEST_CASE("The MPC plans as the sparse reference with no grip known", "[mpc][reference]")
{
  const Drive drive{ .start = { .speed = 5.0 }, .heading = quarter_turn, .speed = 7.0 };

  CHECK(compare_plans(control::AckermannModel{}, control::MpcConfig{}, drive).largest_difference < same_plan);
  CHECK(compare_plans(control::AckermannModel{}, two_axles(), drive).largest_difference < same_plan);
}

TEST_CASE("The MPC plans as the sparse reference along a path", "[mpc][reference]")
{
  const Drive drive{ .start = { .y = 1.5, .yaw = 0.2, .speed = 4.0 },
    .speed = 6.0,
    .grip = 4.0,
    .resistance = 0.4,
    .tracking = control::TrackingMode::position };

  CHECK(compare_plans(control::AckermannModel{}, two_axles(), drive).largest_difference < same_plan);
  auto slower = drive;
  slower.speed = 3.0;
  slower.start.speed = 2.0;
  CHECK(compare_plans(skid_steer(), skid_steer_config(), slower).largest_difference < same_plan);
}

TEST_CASE("The MPC plans as the sparse reference with one friction polygon for the vehicle", "[mpc][reference]")
{
  const Drive drive{
    .start = { .speed = 6.0 }, .heading = quarter_turn, .speed = 6.0, .grip = 2.0, .lateral_gravity = -0.5
  };

  CHECK(compare_plans(control::AckermannModel{}, control::MpcConfig{}, drive).largest_difference < same_plan);
}

TEST_CASE("The MPC plans as the sparse reference with a friction polygon for each axle", "[mpc][reference]")
{
  const Drive drive{ .start = { .speed = 6.0 }, .heading = quarter_turn, .speed = 8.0, .grip = 1.0 };

  CHECK(compare_plans(control::AckermannModel{}, two_axles(), drive).largest_difference < same_plan);
}

TEST_CASE("The MPC plans as the sparse reference while the side slope breaks the friction limit", "[mpc][reference]")
{
  const Drive drive{
    .start = { .speed = 6.0 }, .heading = 0.5, .speed = 6.0, .grip = 1.0, .lateral_gravity = -1.5
  };

  const auto comparison = compare_plans(control::AckermannModel{}, two_axles(), drive);

  CHECK(comparison.largest_slack > broken_limit);
  CHECK(comparison.largest_difference < same_plan);
}

TEST_CASE("The MPC plans as the sparse reference while the load breaks the speed range", "[mpc][reference]")
{
  // The load is more than the drive can carry, so the predicted speed falls below zero.
  const Drive drive{ .start = { .speed = 0.5 }, .speed = 2.0, .resistance = 6.0 };

  const auto comparison = compare_plans(control::AckermannModel{}, two_axles(), drive, 5);

  CHECK(comparison.largest_slack > broken_limit);
  CHECK(comparison.largest_difference < same_plan);
}

TEST_CASE("The MPC of a skid-steer plans as the sparse reference at the limits of its sides", "[mpc][reference]")
{
  const Drive drive{ .start = { .speed = 4.0 }, .heading = quarter_turn, .speed = 4.0, .grip = 3.0, .turn_response = 0.7 };

  CHECK(compare_plans(skid_steer(), skid_steer_config(), drive).largest_difference < same_plan);
}

TEST_CASE("The MPC of a skid-steer plans as the sparse reference while it breaks the limits of its sides",
  "[mpc][reference]")
{
  // The vehicle starts faster than its sides can run.
  auto model = skid_steer();
  model.max_side_speed = 3.0;
  const Drive drive{ .start = { .speed = 4.0 }, .heading = quarter_turn, .speed = 3.0, .grip = 1.2 };

  const auto comparison = compare_plans(model, skid_steer_config(), drive);

  CHECK(comparison.largest_slack > broken_limit);
  CHECK(comparison.largest_difference < same_plan);
}

TEST_CASE("The MPC plans as the sparse reference across a slope that its drive cannot hold", "[mpc][reference]")
{
  // The grip gives 0.9 m/s², and the grade takes about 2 m/s² straight ahead.
  const control::Terrain slope{ .grade_east = 0.2, .grade_north = 0.1, .hills = {} };
  Drive drive{ .start = { .speed = 0.5 }, .heading = 0.3, .speed = 3.0, .grip = 1.0, .lateral_gravity = -0.9 };

  for (const auto tracking : { control::TrackingMode::heading_speed, control::TrackingMode::position }) {
    drive.tracking = tracking;
    const control::TerrainAwareModel<control::AckermannModel> ackermann{ .terrain = slope };
    const control::TerrainAwareModel<control::SkidSteerModel> sides{ .kinematics = skid_steer(), .terrain = slope };

    const auto comparison = compare_plans(ackermann, two_axles(), drive);

    CHECK(comparison.largest_slack > broken_limit);
    CHECK(comparison.largest_difference < same_plan);
    CHECK(compare_plans(sides, skid_steer_config(), drive).largest_difference < same_plan);
  }
}

TEST_CASE("The MPC plans as the sparse reference at a control rate of 1 kHz", "[mpc][reference]")
{
  const Drive drive{
    .start = { .speed = 6.0 }, .heading = quarter_turn, .speed = 6.0, .grip = 1.5, .control_period = 0.001
  };

  CHECK(compare_plans(control::AckermannModel{}, two_axles(), drive).largest_difference < same_plan);
}

TEST_CASE("The MPC plans as the sparse reference with short horizons", "[mpc][reference]")
{
  const Drive drive{ .start = { .speed = 6.0 }, .heading = quarter_turn, .speed = 6.0, .grip = 1.5 };

  for (const int steps : { 1, 2, 5 }) {
    auto config = two_axles();
    config.horizon_steps = steps;
    CHECK(compare_plans(control::AckermannModel{}, config, drive).largest_difference < same_plan);
  }
}

namespace {
auto turning_request(const control::MpcConfig& config, std::optional<double> grip = 1.0) -> control::ControlRequest
{
  const Drive drive{ .start = { .speed = 6.0 }, .heading = quarter_turn, .speed = 6.0 };
  return { .estimate = control::exact_estimate(drive.start, 0.0),
    .reference = reference_of(drive, 0.0, config),
    .previous_command = {},
    .elapsed = 0.05,
    .ground = { .grip = grip } };
}

using AckermannMpc = control::MpcController<control::AckermannModel>;
}// namespace

TEST_CASE("The MPC gives a command within its limits when the solver stops at its cap", "[mpc]")
{
  auto config = two_axles();
  config.solver.max_iterations = 2;
  AckermannMpc controller{ control::AckermannModel{}, config };

  const auto output = controller.compute(turning_request(config));

  CHECK(output.diagnostics.status == control::QpStatus::max_iterations);
  for (const auto& input : output.predicted_inputs) {
    CHECK(input.acceleration >= -config.longitudinal.max_deceleration);
    CHECK(input.acceleration <= config.longitudinal.max_acceleration);
    CHECK(std::abs(input.turn) <= controller.model().max_steering_angle);
  }
}

TEST_CASE("The MPC shows the QP and the answer of its last solve", "[mpc]")
{
  auto config = two_axles();
  config.solver.max_iterations = 10000;
  AckermannMpc controller{ control::AckermannModel{}, config };
  auto request = turning_request(config);

  for (const double speed : { 6.0, 4.0 }) {
    request.estimate.state.speed = speed;
    const auto output = controller.compute(request);

    const auto& answer = controller.qp_solver();
    REQUIRE(output.diagnostics.status == control::QpStatus::solved);
    CHECK(answer.inputs()[0] == Catch::Approx(output.command.acceleration).margin(1e-9));
    CHECK(answer.inputs()[1] == Catch::Approx(output.command.turn).margin(1e-9));
    CHECK(answer.multipliers().size() == controller.qp().variable_count() + controller.qp().row_count());
    // Another solver finds the same answer to the QP.
    control::QpSolver other;
    REQUIRE(other.solve(controller.qp(), config.solver).status == control::QpStatus::solved);
    CHECK((other.inputs() - answer.inputs()).lpNorm<Eigen::Infinity>() < same_plan);
    CHECK((other.slacks() - answer.slacks()).lpNorm<Eigen::Infinity>() < same_plan);
  }
}

TEST_CASE("The MPC plans as a new controller after a change of its horizon", "[mpc]")
{
  auto config = two_axles();
  AckermannMpc changed{ control::AckermannModel{}, config };
  changed.compute(turning_request(config));
  config.horizon_steps = 18;
  changed.set_config(config);
  AckermannMpc fresh{ control::AckermannModel{}, config };

  const auto output = changed.compute(turning_request(config));

  REQUIRE(output.predicted_inputs.size() == 18);
  CHECK(output.predicted_inputs == fresh.compute(turning_request(config)).predicted_inputs);
}

TEST_CASE("The MPC solves on after a change between one friction polygon and one for each axle", "[mpc]")
{
  AckermannMpc controller{ control::AckermannModel{}, control::MpcConfig{} };
  for (const auto& config : { control::MpcConfig{}, two_axles(), control::MpcConfig{} }) {
    controller.set_config(config);
    CHECK(controller.compute(turning_request(config)).diagnostics.status == control::QpStatus::solved);
  }
}

TEST_CASE("The MPC allocates no memory for its QP after the first cycle", "[mpc][allocation]")
{
  const auto config = two_axles();
  const auto model = control::AckermannModel{};
  const auto request = turning_request(config);
  const auto reference = control::prepare_reference(request, model, config);
  const std::vector<control::HorizonStep> steps(static_cast<std::size_t>(config.horizon_steps),
    { .dynamics = control::linearize(model, request.estimate.state, {}, config.step_dt),
      .lateral_force = { .state = { 0.0, 0.0, 0.0, 0.1 }, .input = { 0.0, 12.0 } },
      .yaw_rate = { .state = { 0.0, 0.0, 0.0, 0.1 }, .input = { 0.0, 2.0 } } });
  const std::vector<control::CoupledLimit> limits{
    { .speed_coefficient = 1.0, .turn_coefficient = 0.5, .lower = -7.0, .upper = 7.0 }
  };
  control::MpcQp qp;
  control::QpSolver solver;
  const auto solve_cycle = [&](double speed) {
    const auto& problem = qp.assemble({ .measured = { .speed = speed },
      .steps = steps,
      .reference = reference,
      .weights = config.weights,
      .longitudinal = config.longitudinal,
      .turn = model.turn_limits(),
      .coupled_limits = limits,
      .previous_command = {},
      .first_dt = 0.05,
      .step_dt = config.step_dt,
      .friction_limit = 1.0,
      .grip = 1.0,
      .axle_grip = &*config.axle_grip });
    return solver.solve(problem, config.solver).status;
  };
  REQUIRE(control::is_usable(solve_cycle(6.0)));
  const auto before = allocation_count();

  bool all_usable = true;
  for (const double speed : { 5.9, 5.0, 3.0, 0.0, 6.0 }) { all_usable = control::is_usable(solve_cycle(speed)) and all_usable; }

  const auto allocations = allocation_count() - before;
  CHECK(all_usable);
  CHECK(allocations == 0);
}
