#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <numbers>

#include "control/skid_steer_model.hpp"

using Catch::Approx;

namespace {
const control::SkidSteerModel model{ .track_width = 1.2, .max_track_speed = 4.0 };
static_assert(control::MotionModel<control::SkidSteerModel>);
}// namespace

TEST_CASE("Skid-steer: driving straight travels speed times time along the heading", "[skid_steer_model]")
{
  control::VehicleState state{ .x = 0.0, .y = 0.0, .yaw = std::numbers::pi / 2.0, .speed = 2.0 };
  for (int i = 0; i < 100; ++i) { state = control::step(model, state, { .acceleration = 0.0, .turn = 0.0 }, 0.01); }

  CHECK(state.x == Approx(0.0).margin(1e-9));
  CHECK(state.y == Approx(2.0));
}

TEST_CASE("Skid-steer: constant yaw rate for one revolution returns to the start pose", "[skid_steer_model]")
{
  const double yaw_rate = 0.5;
  const double revolution_time = 2.0 * std::numbers::pi / yaw_rate;
  const int steps = 2000;

  control::VehicleState state{ .x = 0.0, .y = 0.0, .yaw = 0.0, .speed = 2.0 };
  for (int i = 0; i < steps; ++i) {
    state = control::step(model, state, { .acceleration = 0.0, .turn = yaw_rate }, revolution_time / steps);
  }

  CHECK(state.x == Approx(0.0).margin(1e-6));
  CHECK(state.y == Approx(0.0).margin(1e-6));
  CHECK(state.yaw == Approx(2.0 * std::numbers::pi));
}

TEST_CASE("Skid-steer: pivots in place when stationary", "[skid_steer_model]")
{
  control::VehicleState state{ .x = 1.0, .y = 1.0, .yaw = 0.0, .speed = 0.0 };
  for (int i = 0; i < 100; ++i) { state = control::step(model, state, { .acceleration = 0.0, .turn = 0.8 }, 0.01); }

  CHECK(state.yaw == Approx(0.8));
  CHECK(state.x == Approx(1.0));
  CHECK(state.y == Approx(1.0));
}

TEST_CASE("Skid-steer: linearized dynamics are exact at the operating point and first order nearby", "[skid_steer_model]")
{
  const control::VehicleState nominal{ .x = 1.0, .y = -2.0, .yaw = 0.7, .speed = 2.0 };
  const control::ControlInput input{ .acceleration = 0.5, .turn = 0.4 };
  const double dt = 0.05;
  const auto linear = control::linearize(model, nominal, input, dt);
  const control::StateVector dz{ 0.01, -0.02, 0.01, 0.05 };
  const control::InputVector du{ 0.1, 0.05 };

  const auto exact = to_vector(control::step(model, nominal, input, dt));
  const auto at_nominal = (linear.A * to_vector(nominal) + linear.B * to_vector(input) + linear.c).eval();
  const auto perturbed = to_vector(
    control::step(model, control::to_state(to_vector(nominal) + dz), control::to_input(to_vector(input) + du), dt));
  const auto near_nominal =
    (linear.A * (to_vector(nominal) + dz) + linear.B * (to_vector(input) + du) + linear.c).eval();

  CHECK((exact - at_nominal).norm() == Approx(0.0).margin(1e-12));
  CHECK((perturbed - near_nominal).norm() < 2e-3);
}

TEST_CASE("Skid-steer: feedforward yaw rate is speed times curvature", "[skid_steer_model]")
{
  CHECK(model.feedforward_turn(0.2, 3.0) == Approx(0.6));
}

TEST_CASE("Skid-steer: track speeds couple forward speed and yaw rate", "[skid_steer_model]")
{
  const auto limits = model.coupled_limits();
  REQUIRE(limits.size() == 2);

  // The speed of each track, v ± ω · B / 2, must stay within the track speed limit.
  for (const auto& limit : limits) {
    CHECK(limit.speed_coefficient == Approx(1.0));
    CHECK(std::abs(limit.turn_coefficient) == Approx(model.track_width / 2.0));
    CHECK(limit.lower == Approx(-model.max_track_speed));
    CHECK(limit.upper == Approx(model.max_track_speed));
  }
}
