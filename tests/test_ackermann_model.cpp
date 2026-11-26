#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <numbers>

#include "control/ackermann_model.hpp"

using Catch::Approx;

namespace {
const control::AckermannModel model{ .wheelbase = 2.5 };
static_assert(control::MotionModel<control::AckermannModel>);
}// namespace

TEST_CASE("Ackermann: driving straight travels speed times time along the heading", "[ackermann_model]")
{
  control::VehicleState state{ .x = 0.0, .y = 0.0, .yaw = 0.0, .speed = 4.0 };
  for (int i = 0; i < 100; ++i) { state = control::step(model, state, { .acceleration = 0.0, .turn = 0.0 }, 0.01); }

  CHECK(state.x == Approx(4.0));
  CHECK(state.y == Approx(0.0).margin(1e-9));
  CHECK(state.yaw == Approx(0.0).margin(1e-9));
}

TEST_CASE("Ackermann: constant steering for one turning circle returns to the start pose", "[ackermann_model]")
{
  const double steering = 0.3;
  const double speed = 3.0;
  const double radius = model.wheelbase / std::tan(steering);
  const double circle_time = 2.0 * std::numbers::pi * radius / speed;
  const int steps = 2000;

  control::VehicleState state{ .x = 0.0, .y = 0.0, .yaw = 0.0, .speed = speed };
  for (int i = 0; i < steps; ++i) {
    state = control::step(model, state, { .acceleration = 0.0, .turn = steering }, circle_time / steps);
  }

  CHECK(state.x == Approx(0.0).margin(1e-6));
  CHECK(state.y == Approx(0.0).margin(1e-6));
  CHECK(state.yaw == Approx(2.0 * std::numbers::pi));
}

TEST_CASE("Ackermann: cannot change heading while stationary", "[ackermann_model]")
{
  control::VehicleState state{ .x = 0.0, .y = 0.0, .yaw = 0.0, .speed = 0.0 };
  for (int i = 0; i < 100; ++i) { state = control::step(model, state, { .acceleration = 0.0, .turn = 0.5 }, 0.01); }

  CHECK(state.yaw == Approx(0.0).margin(1e-12));
}

TEST_CASE("Ackermann: linearized dynamics reproduce the nonlinear step at the operating point", "[ackermann_model]")
{
  const control::VehicleState nominal{ .x = 1.0, .y = -2.0, .yaw = 0.7, .speed = 5.0 };
  const control::ControlInput input{ .acceleration = 0.5, .turn = 0.2 };
  const double dt = 0.05;
  const auto linear = control::linearize(model, nominal, input, dt);

  const auto exact = to_vector(control::step(model, nominal, input, dt));
  const auto predicted = (linear.A * to_vector(nominal) + linear.B * to_vector(input) + linear.c).eval();

  CHECK((exact - predicted).norm() == Approx(0.0).margin(1e-12));
}

TEST_CASE("Ackermann: linearized dynamics predict small perturbations to first order", "[ackermann_model]")
{
  const control::VehicleState nominal{ .x = 1.0, .y = -2.0, .yaw = 0.7, .speed = 5.0 };
  const control::ControlInput input{ .acceleration = 0.5, .turn = 0.2 };
  const double dt = 0.05;
  const auto linear = control::linearize(model, nominal, input, dt);
  const control::StateVector dz{ 0.01, -0.02, 0.01, 0.05 };
  const control::InputVector du{ 0.1, 0.01 };

  const auto perturbed = to_vector(
    control::step(model, control::to_state(to_vector(nominal) + dz), control::to_input(to_vector(input) + du), dt));
  const auto predicted =
    (linear.A * (to_vector(nominal) + dz) + linear.B * (to_vector(input) + du) + linear.c).eval();

  CHECK((perturbed - predicted).norm() < 2e-3);
}

TEST_CASE("Ackermann: feedforward steering follows a curvature", "[ackermann_model]")
{
  CHECK(model.feedforward_turn(0.1, 5.0) == Approx(std::atan(model.wheelbase * 0.1)));
  CHECK(model.coupled_limits().empty());
}
