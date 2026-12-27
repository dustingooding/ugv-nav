#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>

#include "control/grip_estimator.hpp"
#include "control/vehicle_body.hpp"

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
  // Braking at the traction limit leaves no grip for cornering. The vehicle gets none of the demanded turn.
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

TEST_CASE("A slide the sensors confirm drops the grip estimate at once to what the tires delivered", "[grip]")
{
  control::GripEstimator estimator{ params };
  const control::PlanarAcceleration delivered{ .longitudinal = -1.0, .lateral = 0.0 };

  estimator.update({ .demanded = delivered, .delivered = delivered, .saturated = true }, dt);

  CHECK(estimator.estimate() == Approx(1.0));
}

TEST_CASE("A slide on very slick ground leaves the grip estimate at the least grip", "[grip]")
{
  auto with_floor = params;
  with_floor.least_grip = 0.5;
  control::GripEstimator estimator{ with_floor };
  auto slide = sliding(3.0, 0.1);
  slide.saturated = true;

  estimator.update(slide, dt);

  CHECK(estimator.estimate() == Approx(0.5));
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

namespace {
constexpr double stiffness = 27.0;// tire force per unit normal load per unit slip ratio
const control::GripEstimatorParams slip_sensed{ .nominal = nominal,
  .drop_time_constant = 0.2,
  .recovery_rate = 0.05,
  .shortfall_threshold = 0.15,
  .initial = 2.0,
  .probe_rate = 1.0,
  .probe_fraction = 0.75,
  .caution_rate = 0.1,
  .tire_stiffness = stiffness,
  .slip_min_drive = 0.2 };

// The slip ratio that a brush-model tire needs to pass `drive` on ground with grip `grip`.
auto brush_slip(double drive, double grip) -> double
{
  const double used = drive / grip;
  const double peak_slip = 3.0 * grip / (control::standard_gravity * stiffness);
  return (1.0 - std::cbrt(1.0 - used)) * peak_slip;
}

// Straight driving with the tires slipping by `slip_ratio`, and the drive measured within `drive_tolerance`.
auto driving(double drive, double slip_ratio, double drive_tolerance = 0.0) -> control::GripObservation
{
  auto observation = gripping(drive, 0.0);
  observation.slip =
    control::TireSlip{ .ratio = slip_ratio, .ratio_tolerance = 0.0005, .drive = drive, .drive_tolerance = drive_tolerance };
  return observation;
}
}// namespace

TEST_CASE("Tires slipping no more than their stiffness explains prove grip well beyond the cautious start", "[grip]")
{
  control::GripEstimator estimator{ slip_sensed };

  estimator.update(driving(1.1, 1.1 / (control::standard_gravity * stiffness)), dt);

  CHECK(estimator.estimate() > 3.0);
}

TEST_CASE("Tires slipping more than their stiffness explains read the grip the ground has", "[grip]")
{
  auto params = slip_sensed;
  params.initial = nominal;
  control::GripEstimator estimator{ params };
  constexpr double ice = 1.47;

  estimator.update(driving(1.1, brush_slip(1.1, ice)), dt);

  CHECK(estimator.estimate() == Approx(ice).epsilon(0.01));
}

TEST_CASE("With its slip sensed, a light drive says nothing about the grip and caution wears off with time as before",
  "[grip]")
{
  control::GripEstimator estimator{ slip_sensed };

  for (int cycle = 0; cycle < 40; ++cycle) {
    estimator.update(driving(0.5, 0.5 / (control::standard_gravity * stiffness)), dt);
  }

  CHECK(estimator.estimate() == Approx(2.2).margin(0.01));
}

TEST_CASE("A slip the drive's own uncertainty could explain does not lower the grip estimate", "[grip]")
{
  control::GripEstimator estimator{ slip_sensed };

  // A linear tire that passes 0.6 slips this much. The drive is measured as 0.4, within 0.2.
  estimator.update(driving(0.4, 0.6 / (control::standard_gravity * stiffness), 0.2), dt);

  CHECK(estimator.estimate() >= 2.0);
}

TEST_CASE("A slip the drive's uncertainty cannot explain lowers the grip estimate", "[grip]")
{
  control::GripEstimator estimator{ slip_sensed };

  // The same slip, with the drive measured as 0.4 within 0.05. The tire is on the bend of its curve, far below the
  // peak.
  estimator.update(driving(0.4, 0.6 / (control::standard_gravity * stiffness), 0.05), dt);

  CHECK(estimator.estimate() < 2.0);
}

TEST_CASE("Wheels still slipping against a change of drive say nothing about the grip", "[grip]")
{
  control::GripEstimator estimator{ slip_sensed };

  // The vehicle drives again, and the wheels still follow the braking: their slip points backward.
  estimator.update(driving(0.5, -0.004), dt);

  CHECK(estimator.estimate() >= 2.0);
}

TEST_CASE("Tires cornering harder than they drive say nothing about the grip through their slip", "[grip]")
{
  control::GripEstimator estimator{ slip_sensed };

  // A sideways slide: the tires pass 1.4 m/s² across and 0.5 m/s² along. The wheels slip only as much as for a light
  // drive. The longitudinal slip cannot show how much of the grip the cornering uses.
  auto observation = driving(0.5, 0.5 / (control::standard_gravity * stiffness));
  observation.demanded.lateral = 1.4;
  observation.delivered.lateral = 1.4;
  estimator.update(observation, dt);

  CHECK(estimator.estimate() < 2.1);
}

TEST_CASE("Once the slip has read the grip, caution does not wear off while the drive is too light to read it", "[grip]")
{
  auto params = slip_sensed;
  params.initial = nominal;
  params.caution_rate = 0.5;
  control::GripEstimator estimator{ params };
  constexpr double ice = 1.47;
  estimator.update(driving(1.1, brush_slip(1.1, ice)), dt);

  for (int cycle = 0; cycle < 40; ++cycle) { estimator.update(driving(0.1, 0.1 / (control::standard_gravity * stiffness)), dt); }

  CHECK(estimator.estimate() == Approx(ice).epsilon(0.01));
}

TEST_CASE("Once the slip has read the grip, a heavier drive the tires pass without bending raises it", "[grip]")
{
  auto params = slip_sensed;
  params.initial = nominal;
  control::GripEstimator estimator{ params };
  estimator.update(driving(1.1, brush_slip(1.1, 1.47)), dt);

  estimator.update(driving(1.4, brush_slip(1.4, 6.0)), dt);

  CHECK(estimator.estimate() > 2.0);
}

TEST_CASE("After a slide shows only the sliding grip, tires gripping again read the peak grip from their slip", "[grip]")
{
  auto params = slip_sensed;
  params.initial = nominal;
  control::GripEstimator estimator{ params };
  constexpr double ice = 1.47;
  const control::PlanarAcceleration sliding_grip{ .longitudinal = 0.75 * ice, .lateral = 0.0 };
  estimator.update({ .demanded = sliding_grip, .delivered = sliding_grip, .saturated = true }, dt);

  estimator.update(driving(1.1, brush_slip(1.1, ice)), dt);

  CHECK(estimator.estimate() == Approx(ice).epsilon(0.01));
}

TEST_CASE("After a slide on ice, a light slip on good ground raises the grip estimate at once", "[grip]")
{
  control::GripEstimator estimator{ slip_sensed };
  auto slide = driving(1.1, 0.2);
  slide.saturated = true;
  estimator.update(slide, dt);
  REQUIRE(estimator.estimate() <= Approx(1.1));

  // The tires pass the same drive again, and slip as little as tires on dry ground do.
  estimator.update(driving(1.1, brush_slip(1.1, nominal)), dt);

  CHECK(estimator.estimate() > 1.5);
}

TEST_CASE("Once the slip has read the grip, cornering on most of it raises it no further than what is delivered",
  "[grip]")
{
  auto params = slip_sensed;
  params.initial = nominal;
  control::GripEstimator estimator{ params };
  constexpr double ice = 1.47;
  estimator.update(driving(1.1, brush_slip(1.1, ice)), dt);

  // Cornering at 1.2 m/s² with a light drive. The slip gives no reading, and the tires are near their grip.
  auto cornering = driving(0.3, brush_slip(std::hypot(0.3, 1.2), ice) * 0.3 / std::hypot(0.3, 1.2));
  cornering.demanded.lateral = 1.2;
  cornering.delivered.lateral = 1.2;
  for (int cycle = 0; cycle < 20; ++cycle) { estimator.update(cornering, dt); }

  CHECK(estimator.estimate() == Approx(ice).epsilon(0.01));
}

TEST_CASE("On a slope, tires pressed less onto the ground slip more for a drive, and still read its grip", "[grip]")
{
  auto params = slip_sensed;
  params.initial = nominal;
  control::GripEstimator estimator{ params };
  constexpr double grip = 7.0;
  // On a 35% grade, gravity pushes the tires onto the ground with 0.94 g. Thus they pass less force per unit slip.
  const double normal_gravity = 0.94 * control::standard_gravity;
  const double drive = 2.4;
  const double slip = (1.0 - std::cbrt(1.0 - drive / grip)) * 3.0 * grip / (normal_gravity * stiffness);
  auto climbing = driving(drive, slip);
  climbing.slip->normal_gravity = normal_gravity;

  estimator.update(climbing, dt);

  CHECK(estimator.estimate() == Approx(grip).epsilon(0.02));
}

TEST_CASE("A slide that a sensor confirms reads the delivered grip within the acceleration and sliding tolerances",
  "[grip][reading]")
{
  control::GripEstimator estimator{ params };
  auto observation = sliding(3.0, 1.3);
  observation.saturated = true;
  observation.acceleration_tolerance = 0.1;

  estimator.update(observation, dt);

  const auto reading = estimator.reading();
  REQUIRE(reading.has_value());
  CHECK(reading->value == Approx(1.3));
  CHECK(reading->tolerance == Approx(std::hypot(0.1, params.sliding_tolerance * 1.3)));
  CHECK_FALSE(reading->least);
}

TEST_CASE("A slide that only the shortfall shows reads the delivered grip with the sliding tolerance added",
  "[grip][reading]")
{
  auto shortfall_params = params;
  shortfall_params.sliding_tolerance = 0.2;
  control::GripEstimator estimator{ shortfall_params };
  auto observation = sliding(3.0, 1.5);
  observation.acceleration_tolerance = 0.1;

  estimator.update(observation, dt);

  const auto reading = estimator.reading();
  REQUIRE(reading.has_value());
  CHECK(reading->value == Approx(1.5));
  CHECK(reading->tolerance == Approx(std::hypot(0.1, 0.2 * 1.5)));
  CHECK_FALSE(reading->least);
}

TEST_CASE("Grip delivered without a slide reads as a least grip", "[grip][reading]")
{
  control::GripEstimator estimator{ params };
  auto observation = gripping(1.2, 1.6);
  observation.acceleration_tolerance = 0.1;

  estimator.update(observation, dt);

  const auto reading = estimator.reading();
  REQUIRE(reading.has_value());
  CHECK(reading->value == Approx(2.0));
  CHECK(reading->tolerance == Approx(0.1));
  CHECK(reading->least);
}

TEST_CASE("The cautious estimate is never a reading", "[grip][reading]")
{
  auto cautious = params;
  cautious.initial = 2.0;
  cautious.caution_rate = 1.0;
  control::GripEstimator estimator{ cautious };

  estimator.update({}, dt);

  CHECK_FALSE(estimator.reading().has_value());
  CHECK(estimator.estimate() > 2.0);
}

TEST_CASE("Tire slip on the bend of the curve reads the grip that it shows", "[grip][reading]")
{
  auto bend_params = slip_sensed;
  bend_params.initial = nominal;
  control::GripEstimator estimator{ bend_params };
  constexpr double ice = 1.47;
  auto observation = driving(1.1, brush_slip(1.1, ice));
  observation.acceleration_tolerance = 0.05;

  estimator.update(observation, dt);

  const auto reading = estimator.reading();
  REQUIRE(reading.has_value());
  CHECK(reading->value == Approx(ice).epsilon(0.01));
  CHECK(reading->tolerance > 0.05);
  CHECK(reading->tolerance < 0.5);
  CHECK_FALSE(reading->least);
}

TEST_CASE("Tire slip that its stiffness explains reads as a least grip", "[grip][reading]")
{
  control::GripEstimator estimator{ slip_sensed };

  estimator.update(driving(1.1, 1.1 / (control::standard_gravity * stiffness)), dt);

  const auto reading = estimator.reading();
  REQUIRE(reading.has_value());
  CHECK(reading->least);
  CHECK(reading->value > 3.0);
}

TEST_CASE("A slide whose delivered drive the command limits reads the middle of the range that the IMU allows",
  "[grip][reading]")
{
  control::GripEstimator estimator{ params };
  auto observation = sliding(3.0, 0.2);
  observation.saturated = true;
  observation.acceleration_tolerance = 0.1;
  observation.delivered_unlimited = control::PlanarAcceleration{ .longitudinal = 0.0, .lateral = 1.8 };

  estimator.update(observation, dt);

  const auto reading = estimator.reading();
  REQUIRE(reading.has_value());
  CHECK(reading->value == Approx(1.0));
  CHECK(reading->tolerance == Approx(std::hypot(0.1, 1.6 / std::sqrt(12.0), params.sliding_tolerance * 1.0)));
  // The delivered 0.2 is below the least grip of any ground that a vehicle drives on.
  CHECK(estimator.estimate() == Approx(0.3));
}

TEST_CASE("The grip estimate ignores a shortfall that the noise of the shortfall can explain", "[grip]")
{
  control::GripEstimator estimator{ params };
  auto observation = sliding(2.0, 1.7);
  observation.shortfall_tolerance = 0.12;

  for (int cycle = 0; cycle < 40; ++cycle) { estimator.update(observation, dt); }

  CHECK(estimator.estimate() == Approx(nominal));
  CHECK_FALSE(estimator.sliding());
}

TEST_CASE("The grip estimate counts a shortfall beyond three standard deviations of its noise as a slide", "[grip]")
{
  control::GripEstimator estimator{ params };
  auto observation = sliding(2.0, 1.4);
  observation.shortfall_tolerance = 0.12;

  for (int cycle = 0; cycle < 40; ++cycle) { estimator.update(observation, dt); }

  CHECK(estimator.estimate() == Approx(1.4).margin(0.05));
  CHECK(estimator.sliding());
}

namespace {
// Straight driving as `driving`, with the slip ratio stated within `deviation` (one standard deviation of white noise).
auto driving_noisily(double drive, double slip_ratio, double deviation) -> control::GripObservation
{
  auto observation = driving(drive, slip_ratio, 0.02);
  observation.slip->ratio_deviation = deviation;
  return observation;
}
}// namespace

TEST_CASE("A single slip sample that the slip noise cannot explain does not read the grip", "[grip]")
{
  auto params = slip_sensed;
  params.initial = nominal;
  control::GripEstimator estimator{ params };
  const double linear = 1.1 / (control::standard_gravity * stiffness);
  for (int cycle = 0; cycle < 40; ++cycle) { estimator.update(driving_noisily(1.1, linear, 0.01), dt); }

  estimator.update(driving_noisily(1.1, linear + 0.05, 0.01), dt);

  CHECK(estimator.estimate() > 3.0);
}

TEST_CASE("Noisy slip samples on the bend of the tire curve read the grip the ground has", "[grip]")
{
  auto params = slip_sensed;
  params.initial = nominal;
  control::GripEstimator estimator{ params };
  // Near the peak, the slip is 0.005 more than a linear tire's. Each sample is within 0.001.
  constexpr double ice = 1.47;
  const double slip = brush_slip(1.4, ice);

  for (int cycle = 0; cycle < 200; ++cycle) {
    const double noise = cycle % 2 == 0 ? 0.001 : -0.001;
    estimator.update(driving_noisily(1.4, slip + noise, 0.001), dt);
  }

  CHECK(estimator.estimate() == Approx(ice).epsilon(0.1));
}

namespace {
// A vehicle that starts carefully, and believes at most 20% more grip than the ground has shown.
const control::GripEstimatorParams proving{ .nominal = nominal,
  .recovery_rate = 0.3,
  .initial = 1.5,
  .probe_rate = 1.0,
  .caution_rate = 0.5,
  .headroom = 1.2,
  .urgent_headroom = 3.0,
  .regain_rate = 1.0,
  .slide_fraction = 0.5 };

// The wheels spin while the ground delivers this acceleration.
auto spinning(double delivered) -> control::GripObservation
{
  auto observation = gripping(delivered, 0.0);
  observation.saturated = true;
  return observation;
}

void repeat(control::GripEstimator& estimator, const control::GripObservation& observation, double duration)
{
  for (double time = 0.0; time < duration; time += dt) { estimator.update(observation, dt); }
}
}// namespace

TEST_CASE("The grip estimate does not rise with time past the headroom over the grip that the ground has shown",
  "[grip][headroom]")
{
  control::GripEstimator estimator{ proving };

  repeat(estimator, gripping(1.4, 0.0), 60.0);

  CHECK(estimator.estimate() == Approx(1.2 * 1.4).epsilon(0.01));
}

TEST_CASE("Before the first slide the headroom leaves the grip estimate at its start", "[grip][headroom]")
{
  control::GripEstimator estimator{ proving };

  repeat(estimator, gripping(0.2, 0.0), 10.0);

  CHECK(estimator.estimate() == Approx(1.5));
}

TEST_CASE("The grip estimate follows the grip that a vehicle on good ground uses", "[grip][headroom]")
{
  control::GripEstimator estimator{ proving };

  // The plan uses 90% of the estimate.
  for (int cycle = 0; cycle < 400; ++cycle) { estimator.update(gripping(0.9 * estimator.estimate(), 0.0), dt); }

  CHECK(estimator.estimate() == Approx(nominal));
}

TEST_CASE("One noisy reading of the acceleration does not raise the headroom", "[grip][headroom]")
{
  control::GripEstimator noisy{ proving };
  repeat(noisy, gripping(1.0, 0.0), 5.0);
  noisy.update(spinning(0.8), dt);

  auto spike = gripping(0.8, 0.0);
  spike.delivered.longitudinal = 1.6;
  noisy.update(spike, 0.001);
  repeat(noisy, gripping(0.5, 0.0), 0.05);

  CHECK(noisy.estimate() < 1.65);
  repeat(noisy, spinning(0.8), dt);
  repeat(noisy, gripping(0.5, 0.0), 30.0);
  CHECK(noisy.estimate() == Approx(1.2 * 0.8).epsilon(0.02));
}

TEST_CASE("A vehicle that a low grip estimate holds at rest tries the ground again after some seconds",
  "[grip][headroom]")
{
  control::GripEstimator estimator{ proving };

  const control::GripObservation standing{ .demanded = {}, .delivered = {}, .at_rest = true };

  repeat(estimator, standing, 4.0);
  CHECK(estimator.estimate() == Approx(1.5));

  repeat(estimator, standing, 10.0);

  CHECK(estimator.estimate() > 4.0);
}

TEST_CASE("Wheels that spin lower the grip estimate below what the slide delivers, and it returns soon after",
  "[grip][headroom]")
{
  control::GripEstimator estimator{ proving };
  repeat(estimator, gripping(1.3, 0.0), 5.0);

  estimator.update(spinning(1.0), dt);
  CHECK(estimator.estimate() == Approx(0.5));

  repeat(estimator, gripping(0.4, 0.0), 0.7);
  CHECK(estimator.estimate() == Approx(1.0).margin(0.1));
}

TEST_CASE("Before the first slide the grip estimate rises to its ceiling for that time, and after a slide not", "[grip][headroom]")
{
  auto params = proving;
  params.ceiling_before_slide = 2.1;
  control::GripEstimator estimator{ params };
  repeat(estimator, gripping(0.2, 0.0), 10.0);
  CHECK(estimator.estimate() == Approx(2.1));

  estimator.update(spinning(1.0), dt);
  repeat(estimator, gripping(0.2, 0.0), 30.0);

  CHECK(estimator.estimate() <= 1.2 * 1.0 + 1e-9);
}

TEST_CASE("A shortfall that no sensor confirms does not lower the proven grip", "[grip][headroom]")
{
  control::GripEstimator estimator{ proving };
  repeat(estimator, gripping(1.4, 0.0), 5.0);

  estimator.update(sliding(0.6, 0.0), dt);
  repeat(estimator, gripping(1.0, 0.0), 30.0);

  CHECK(estimator.estimate() == Approx(1.2 * 1.4).epsilon(0.01));
}

TEST_CASE("A slide under a light force leaves enough grip to steer and brake", "[grip][headroom]")
{
  control::GripEstimator estimator{ proving };

  estimator.update(spinning(0.02), dt);

  CHECK(estimator.estimate() == Approx(0.3));
}

TEST_CASE("The grip estimate of a vehicle that outruns its plan rises quickly to the headroom", "[grip][headroom]")
{
  auto params = proving;
  params.recovery_rate = 0.05;
  control::GripEstimator planned{ params };
  repeat(planned, gripping(1.0, 0.0), 5.0);
  planned.update(spinning(1.0), dt);
  repeat(planned, gripping(1.0, 0.0), 0.5);
  auto outrunning = planned;
  outrunning.set_braking_need(control::BrakingNeed::more);

  repeat(planned, gripping(1.0, 0.0), 0.3);
  repeat(outrunning, gripping(1.0, 0.0), 0.3);

  CHECK(planned.estimate() < 1.05);
  CHECK(outrunning.estimate() == Approx(1.2).epsilon(0.02));
}

TEST_CASE("In an urgent stop the grip estimate runs ahead of the braking until the wheels lock", "[grip][headroom]")
{
  control::GripEstimator estimator{ proving };
  repeat(estimator, gripping(1.3, 0.0), 5.0);

  estimator.set_braking_need(control::BrakingNeed::urgent);
  CHECK(estimator.estimate() == Approx(3.0 * 1.3).epsilon(0.05));

  estimator.update(spinning(-1.0), dt);
  repeat(estimator, gripping(-0.9, 0.0), 3.0);
  CHECK(estimator.estimate() <= 1.2 * 1.0 + 1e-9);
}

TEST_CASE("The next urgent stop looks for the limit of the grip again", "[grip][headroom]")
{
  control::GripEstimator estimator{ proving };
  repeat(estimator, gripping(1.3, 0.0), 5.0);
  estimator.set_braking_need(control::BrakingNeed::urgent);
  estimator.update(spinning(-1.0), dt);
  estimator.set_braking_need(control::BrakingNeed::planned);
  REQUIRE(estimator.estimate() < 1.0);

  estimator.set_braking_need(control::BrakingNeed::urgent);

  CHECK(estimator.estimate() == Approx(3.0 * 1.0));
}

TEST_CASE("After a reset the grip estimate has proven nothing", "[grip][headroom]")
{
  control::GripEstimator estimator{ proving };
  repeat(estimator, gripping(4.0, 0.0), 10.0);

  estimator.reset();
  repeat(estimator, gripping(0.2, 0.0), 10.0);

  CHECK(estimator.estimate() == Approx(1.5));
}
