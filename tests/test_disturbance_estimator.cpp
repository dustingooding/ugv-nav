#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "control/disturbance_estimator.hpp"

using Catch::Approx;

namespace {
constexpr double time_constant = 0.5;
constexpr double bound = 5.0;
constexpr double dt = 0.05;

// One control interval in which the vehicle decelerated `extra` more than the model predicted.
void observe_extra_deceleration(control::LongitudinalDisturbanceEstimator& estimator, double extra)
{
  const double predicted = 2.0;
  estimator.update(predicted, predicted - extra * dt, dt);
}
}// namespace

TEST_CASE("The disturbance estimate starts at zero", "[disturbance]")
{
  const control::LongitudinalDisturbanceEstimator estimator{ time_constant, bound };

  CHECK(estimator.estimate() == 0.0);
}

TEST_CASE("The disturbance estimate converges to a persistent unmodeled deceleration", "[disturbance]")
{
  control::LongitudinalDisturbanceEstimator estimator{ time_constant, bound };

  for (int cycle = 0; cycle < 200; ++cycle) { observe_extra_deceleration(estimator, 2.0); }

  CHECK(estimator.estimate() == Approx(2.0).margin(1e-3));
}

TEST_CASE("The disturbance estimate filters a single sample rather than jumping to it", "[disturbance]")
{
  control::LongitudinalDisturbanceEstimator estimator{ time_constant, bound };

  observe_extra_deceleration(estimator, 2.0);

  CHECK(estimator.estimate() > 0.0);
  CHECK(estimator.estimate() < 0.5);
}

TEST_CASE("The disturbance estimate also learns an unmodeled push (negative load)", "[disturbance]")
{
  control::LongitudinalDisturbanceEstimator estimator{ time_constant, bound };

  for (int cycle = 0; cycle < 200; ++cycle) { observe_extra_deceleration(estimator, -1.0); }

  CHECK(estimator.estimate() == Approx(-1.0).margin(1e-3));
}

TEST_CASE("The disturbance estimate holds while the vehicle is at rest and expected to stay at rest", "[disturbance]")
{
  control::LongitudinalDisturbanceEstimator estimator{ time_constant, bound };
  for (int cycle = 0; cycle < 200; ++cycle) { observe_extra_deceleration(estimator, 2.0); }

  // Parked: the model predicts no motion and the sensors measure none, so the interval shows nothing about the load.
  for (int cycle = 0; cycle < 200; ++cycle) { estimator.update(0.0, 0.0, dt); }

  CHECK(estimator.estimate() == Approx(2.0).margin(1e-3));
}

TEST_CASE("The disturbance estimate stays within its bound", "[disturbance]")
{
  control::LongitudinalDisturbanceEstimator estimator{ time_constant, bound };

  for (int cycle = 0; cycle < 200; ++cycle) { observe_extra_deceleration(estimator, 50.0); }

  CHECK(estimator.estimate() == Approx(bound));
}

TEST_CASE("Resetting the disturbance estimate returns it to zero", "[disturbance]")
{
  control::LongitudinalDisturbanceEstimator estimator{ time_constant, bound };
  for (int cycle = 0; cycle < 20; ++cycle) { observe_extra_deceleration(estimator, 2.0); }

  estimator.reset();

  CHECK(estimator.estimate() == 0.0);
}

TEST_CASE("A non-positive time constant disables the disturbance estimate", "[disturbance]")
{
  control::LongitudinalDisturbanceEstimator estimator{ 0.0, bound };

  for (int cycle = 0; cycle < 20; ++cycle) { observe_extra_deceleration(estimator, 2.0); }

  CHECK(estimator.estimate() == 0.0);
}

