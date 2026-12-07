#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "control/skid_steer_model.hpp"
#include "control/turn_response.hpp"

using Catch::Approx;

namespace {
constexpr double dt = 0.05;
constexpr int yaw_rate_row = 2;
constexpr int speed_rate_row = 3;

auto estimator() -> control::TurnResponseEstimator
{
  return control::TurnResponseEstimator{ { .time_constant = 1.0, .min_yaw_rate = 0.05, .least_response = 0.1 } };
}

void observe(control::TurnResponseEstimator& estimator, double commanded, double measured, double seconds)
{
  for (double t = 0.0; t < seconds; t += dt) { estimator.update(commanded, measured, dt); }
}
}// namespace

TEST_CASE("Turn response starts at the commanded turn", "[turn_response]")
{
  CHECK(estimator().estimate() == 1.0);
}

TEST_CASE("Turn response learns the fraction of the commanded yaw rate that the body turns", "[turn_response]")
{
  auto learner = estimator();
  observe(learner, 0.8, 0.24, 6.0);
  CHECK(learner.estimate() == Approx(0.3).margin(0.01));
}

TEST_CASE("Turn response learns the same fraction in a right turn", "[turn_response]")
{
  auto learner = estimator();
  observe(learner, -0.8, -0.24, 6.0);
  CHECK(learner.estimate() == Approx(0.3).margin(0.01));
}

TEST_CASE("Turn response learns nothing from a commanded yaw rate below its least value", "[turn_response]")
{
  auto learner = estimator();
  observe(learner, 0.02, 0.0, 6.0);
  CHECK(learner.estimate() == 1.0);
}

TEST_CASE("Turn response stays at least at its least value while the body barely turns", "[turn_response]")
{
  auto learner = estimator();
  observe(learner, 0.8, 0.01, 10.0);
  CHECK(learner.estimate() == Approx(0.1));
}

TEST_CASE("Turn response learns nothing while the body turns against the command, as it does in a yaw reversal",
  "[turn_response]")
{
  auto learner = estimator();
  observe(learner, 0.8, -0.3, 10.0);
  CHECK(learner.estimate() == 1.0);
}

TEST_CASE("Turn response is at most the commanded turn while the body turns faster", "[turn_response]")
{
  auto learner = estimator();
  observe(learner, 0.4, 0.6, 6.0);
  CHECK(learner.estimate() == 1.0);
}

TEST_CASE("Turn response with no time constant does not learn", "[turn_response]")
{
  control::TurnResponseEstimator learner{ { .time_constant = 0.0 } };
  observe(learner, 0.8, 0.24, 6.0);
  CHECK(learner.estimate() == 1.0);
}

TEST_CASE("Turn response goes back to the commanded turn at reset", "[turn_response]")
{
  auto learner = estimator();
  observe(learner, 0.8, 0.24, 6.0);
  learner.reset();
  CHECK(learner.estimate() == 1.0);
}

TEST_CASE("A model with a turn response yaws at that fraction of its turn input", "[turn_response]")
{
  const control::SkidSteerModel model{};
  const control::WithTurnResponse turned{ .model = model, .response = 0.4 };
  const control::VehicleState state{ .x = 0.0, .y = 0.0, .yaw = 0.0, .speed = 2.0 };
  const control::ControlInput input{ .acceleration = 0.5, .turn = 1.0 };

  const auto rate = turned.derivative(state, input);
  CHECK(rate[yaw_rate_row] == Approx(0.4));
  CHECK(rate[speed_rate_row] == Approx(0.5));
  CHECK(turned.jacobians(state, input).input(yaw_rate_row, 1) == Approx(0.4));
}

TEST_CASE("A model with a turn response feeds forward the turn input that gives the yaw rate of the path",
  "[turn_response]")
{
  const control::SkidSteerModel model{};
  const control::WithTurnResponse turned{ .model = model, .response = 0.4 };

  CHECK(turned.feedforward_turn(0.2, 2.0) == Approx(1.0));
}
