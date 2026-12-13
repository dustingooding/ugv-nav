#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>

#include "sim/default_tuning.hpp"

using Catch::Approx;
using sim::AckermannDefaults;
using sim::XMaxxDefaults;

TEST_CASE("The X-Maxx controller model has the geometry and steering limits of the X-Maxx plant")
{
  const auto model = XMaxxDefaults::model();
  const auto plant = XMaxxDefaults::plant();

  CHECK(model.wheelbase == Approx(control::wheelbase(plant.axles)));
  CHECK(model.max_steering_angle == Approx(plant.steering.max_steering_angle));
  CHECK(model.max_steering_rate == Approx(plant.steering.max_steering_rate));
}

TEST_CASE("The X-Maxx controller plans within the limits, the grip and the axle layout of the X-Maxx plant")
{
  const auto plant = XMaxxDefaults::plant();
  const auto mpc = XMaxxDefaults::mpc();

  CHECK(mpc.longitudinal == plant.longitudinal);
  CHECK(mpc.grip.nominal == Approx(plant.body.traction_coefficient * control::standard_gravity));
  CHECK(mpc.grip.tire_stiffness == Approx(plant.tires.longitudinal_stiffness));
  REQUIRE(mpc.axle_grip.has_value());
  CHECK(mpc.axle_grip->mass == Approx(plant.body.mass));
  CHECK(control::wheelbase(mpc.axle_grip->axles) == Approx(control::wheelbase(plant.axles)));
}

TEST_CASE("The X-Maxx rejoins its path on a turn that its own steering can make, tighter than the car's")
{
  const auto model = XMaxxDefaults::model();
  const double full_lock_radius = model.wheelbase / std::tan(model.max_steering_angle);

  const double radius = XMaxxDefaults::speed_profile().turning_radius;

  CHECK(radius > full_lock_radius);
  CHECK(radius < AckermannDefaults::speed_profile().turning_radius);
}

TEST_CASE("The X-Maxx guidance holds the truck closer to its path than the car's guidance holds the car")
{
  const auto x_maxx = XMaxxDefaults::guidance();
  const auto car = AckermannDefaults::guidance();

  CHECK(x_maxx.cross_track_deadband < car.cross_track_deadband);
  CHECK(x_maxx.waypoint_tolerance < car.waypoint_tolerance);
  CHECK(x_maxx.recovery_distance < car.recovery_distance);
}
