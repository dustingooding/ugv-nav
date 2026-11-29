#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>

#include "control/grip_estimator.hpp"

using Catch::Approx;

namespace {
constexpr double nominal = 8.0;
constexpr double dt = 0.05;
const control::GripEstimatorParams params{
  .nominal = nominal, .drop_time_constant = 0.2, .recovery_rate = 0.3, .shortfall_threshold = 0.15
};

auto sliding(double demanded, double delivered) -> control::GripObservation
{
  return { .demanded = { .longitudinal = 0.0, .lateral = demanded }, .delivered = { .longitudinal = 0.0, .lateral = delivered } };
}

auto gripping(double longitudinal, double lateral) -> control::GripObservation
{
  const control::PlanarAcceleration acceleration{ .longitudinal = longitudinal, .lateral = lateral };
  return { .demanded = acceleration, .delivered = acceleration };
}
}// namespace

TEST_CASE("The grip estimate starts at the nominal grip", "[grip]")
{
  const control::GripEstimator estimator{ params };

  CHECK(estimator.estimate() == nominal);
}

TEST_CASE("The grip estimate drops to what the ground delivers while the vehicle slides", "[grip]")
{
  control::GripEstimator estimator{ params };

  for (int cycle = 0; cycle < 40; ++cycle) { estimator.update(sliding(3.0, 1.3), dt); }

  CHECK(estimator.estimate() == Approx(1.3).margin(0.05));
}

TEST_CASE("The grip estimate counts drive and cornering together", "[grip]")
{
  control::GripEstimator estimator{ params };
  const control::GripObservation braking_into_a_slide{ .demanded = { .longitudinal = -2.0, .lateral = 2.0 },
    .delivered = { .longitudinal = -0.8, .lateral = 0.6 } };

  for (int cycle = 0; cycle < 40; ++cycle) { estimator.update(braking_into_a_slide, dt); }

  CHECK(estimator.estimate() == Approx(1.0).margin(0.05));
}

TEST_CASE("The grip estimate counts a cornering shortfall as a slide even while braking hard", "[grip]")
{
  // Braking at the traction limit leaves nothing for cornering: the turn asked for is not delivered at all.
  control::GripEstimator estimator{ params };
  const control::GripObservation braking_through_a_turn{ .demanded = { .longitudinal = -1.2, .lateral = 0.55 },
    .delivered = { .longitudinal = -1.2, .lateral = 0.0 } };

  for (int cycle = 0; cycle < 40; ++cycle) { estimator.update(braking_through_a_turn, dt); }

  CHECK(estimator.estimate() == Approx(1.2).margin(0.05));
}

TEST_CASE("The grip estimate holds while the ground delivers what was asked", "[grip]")
{
  control::GripEstimator estimator{ params };

  for (int cycle = 0; cycle < 40; ++cycle) { estimator.update(gripping(1.0, 1.5), dt); }

  CHECK(estimator.estimate() == Approx(nominal));
}

TEST_CASE("The grip estimate ignores a shortfall too small to tell from noise", "[grip]")
{
  control::GripEstimator estimator{ params };

  for (int cycle = 0; cycle < 40; ++cycle) { estimator.update(sliding(2.0, 1.9), dt); }

  CHECK(estimator.estimate() == Approx(nominal));
}

TEST_CASE("The grip estimate drops to the delivered drive while the wheels slip", "[grip]")
{
  control::GripEstimator estimator{ params };
  const control::PlanarAcceleration delivered{ .longitudinal = 1.0, .lateral = 0.0 };

  for (int cycle = 0; cycle < 40; ++cycle) {
    estimator.update({ .demanded = delivered, .delivered = delivered, .saturated = true }, dt);
  }

  CHECK(estimator.estimate() == Approx(1.0).margin(0.05));
}

TEST_CASE("A slide the sensors confirm drops the grip estimate at once to what the tyres delivered", "[grip]")
{
  control::GripEstimator estimator{ params };
  const control::PlanarAcceleration delivered{ .longitudinal = -1.0, .lateral = 0.0 };

  estimator.update({ .demanded = delivered, .delivered = delivered, .saturated = true }, dt);

  CHECK(estimator.estimate() == Approx(1.0));
}

TEST_CASE("The grip estimate recovers slowly toward nominal once the vehicle grips again", "[grip]")
{
  control::GripEstimator estimator{ params };
  for (int cycle = 0; cycle < 40; ++cycle) { estimator.update(sliding(3.0, 1.0), dt); }
  const double after_slide = estimator.estimate();

  for (int cycle = 0; cycle < 20; ++cycle) { estimator.update(gripping(0.5, 0.5), dt); }
  const double after_one_second = estimator.estimate();
  for (int cycle = 0; cycle < 1000; ++cycle) { estimator.update(gripping(0.5, 0.5), dt); }

  CHECK(after_one_second == Approx(after_slide + params.recovery_rate).margin(1e-6));
  CHECK(estimator.estimate() == Approx(nominal));
}

TEST_CASE("The grip estimate rises at once to grip the ground is seen to deliver", "[grip]")
{
  control::GripEstimator estimator{ params };
  for (int cycle = 0; cycle < 40; ++cycle) { estimator.update(sliding(3.0, 1.0), dt); }

  estimator.update(gripping(2.0, 3.0), dt);

  CHECK(estimator.estimate() >= std::hypot(2.0, 3.0));
}

TEST_CASE("Resetting the grip estimate returns it to nominal", "[grip]")
{
  control::GripEstimator estimator{ params };
  for (int cycle = 0; cycle < 40; ++cycle) { estimator.update(sliding(3.0, 1.0), dt); }

  estimator.reset();

  CHECK(estimator.estimate() == nominal);
}

namespace {
const control::GripEstimatorParams cautious{ .nominal = nominal,
  .drop_time_constant = 0.2,
  .recovery_rate = 0.05,
  .shortfall_threshold = 0.15,
  .initial = 2.0,
  .probe_rate = 1.0,
  .probe_fraction = 0.75,
  .caution_rate = 0.1 };
}// namespace

TEST_CASE("A cautious grip estimate starts below nominal, and resetting returns it there", "[grip]")
{
  control::GripEstimator estimator{ cautious };
  CHECK(estimator.estimate() == Approx(2.0));

  for (int cycle = 0; cycle < 20; ++cycle) { estimator.update(gripping(0.0, 0.5 * estimator.estimate()), dt); }
  estimator.reset();

  CHECK(estimator.estimate() == Approx(2.0));
}

TEST_CASE("A cautious grip estimate rises while the vehicle uses most of it without sliding", "[grip]")
{
  control::GripEstimator estimator{ cautious };

  for (int cycle = 0; cycle < 20; ++cycle) { estimator.update(gripping(0.8 * estimator.estimate(), 0.0), dt); }

  CHECK(estimator.estimate() == Approx(3.0).margin(0.1));
}

TEST_CASE("A cautious grip estimate creeps up at the caution rate while the vehicle asks little of it", "[grip]")
{
  control::GripEstimator estimator{ cautious };

  for (int cycle = 0; cycle < 20; ++cycle) { estimator.update(gripping(0.5, 0.0), dt); }

  CHECK(estimator.estimate() == Approx(2.1).margin(0.01));
}

TEST_CASE("Caution wears off as the vehicle drives without sliding; the grip a slide showed recovers slowly", "[grip]")
{
  auto params = cautious;
  params.caution_rate = 0.5;
  control::GripEstimator estimator{ params };

  for (int cycle = 0; cycle < 200; ++cycle) { estimator.update(gripping(0.5, 0.0), dt); }
  CHECK(estimator.estimate() == Approx(7.0).margin(0.05));

  for (int cycle = 0; cycle < 40; ++cycle) { estimator.update(sliding(3.0, 1.0), dt); }
  for (int cycle = 0; cycle < 200; ++cycle) { estimator.update(gripping(0.5, 0.0), dt); }
  CHECK(estimator.estimate() == Approx(1.5).margin(0.05));
}
