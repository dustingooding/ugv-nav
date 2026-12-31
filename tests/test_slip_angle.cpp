#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <limits>

#include "control/ground_estimator.hpp"
#include "control/slip_angle.hpp"
#include "cornering_truck.hpp"

using Catch::Approx;

namespace {
constexpr double nominal_grip = 8.83;
constexpr double stated_stiffness = 8.0;
constexpr double ice = 0.135;// μ
constexpr double grip_on_ice = ice * control::standard_gravity;

auto truck_layout() -> control::AxleGripLayout
{
  control::AxleGripLayout layout;
  layout.chassis.center_of_mass = Eigen::Translation3d{ 0.24, 0.0, 0.19 };
  layout.chassis.inertia = Eigen::Vector3d{ 0.4, 0.7, 0.87 }.asDiagonal();
  layout.axles.front = Eigen::Translation3d{ 0.48, 0.0, 0.0 };
  layout.axles.rear = Eigen::Isometry3d::Identity();
  layout.mass = 11.62;
  return layout;
}

auto truck_estimator() -> control::GroundEstimator<control::AckermannModel>
{
  control::GroundEstimatorConfig config;
  config.longitudinal = { .max_acceleration = 6.0, .max_deceleration = 6.0, .max_speed = 18.0 };
  config.axle_grip = truck_layout();
  config.grip.nominal = nominal_grip;
  config.slip_angle.cornering_stiffness = stated_stiffness;
  return { control::AckermannModel{ .wheelbase = 0.48, .max_steering_angle = 0.45, .max_steering_rate = 4.0 }, config };
}

// Pulls away on a side slope of 10% while it steers a little uphill.
auto pulls_away_on_a_side_slope() -> Maneuver
{
  return { .speed = 1.0, .drive = 1.9, .steering = [](double) { return 0.0118; }, .duration = 1.5 };
}

// Steers from straight into a corner within 0.4 s, at the cruise speed.
auto steers_into_a_corner(double steering) -> Maneuver
{
  return { .speed = 4.0,
    .drive = 0.0,
    .steering = [steering](double time) { return steering * std::clamp(time / 0.4, 0.0, 1.0); },
    .duration = 2.0 };
}

constexpr double comfortable_steering = 0.083;// 2.5 m/s² with stiff tires at 4 m/s
constexpr double hard_steering = 0.15;// far more than ice carries at 4 m/s
}// namespace

TEST_CASE("Tires need equal slip angles at both axles in a steady turn with equal loads", "[slip_angle]")
{
  const auto angles = control::linear_slip_angles(truck_layout(), 8.0, { .lateral_acceleration = 2.0 });

  CHECK(angles.front == Approx(2.0 / (8.0 * control::standard_gravity)));
  CHECK(angles.rear == Approx(angles.front));
}

TEST_CASE("Tires on a side slope need slip angles against its pull while the truck drives straight", "[slip_angle]")
{
  const auto angles = control::linear_slip_angles(truck_layout(), 8.0, { .lateral_gravity = -1.0, .normal_gravity = 9.76 });

  CHECK(angles.front == Approx(1.0 / (8.0 * 9.76)));
}

TEST_CASE("The front tires need a larger slip angle than the rear tires while a drive takes load from them", "[slip_angle]")
{
  const auto angles = control::linear_slip_angles(
    truck_layout(), 8.0, { .longitudinal_acceleration = 2.0, .lateral_acceleration = 1.0 });

  // The height of the center of mass over the wheelbase moves 2.0 · 0.19 / 0.48 of load to the rear.
  CHECK(angles.front == Approx(0.5 / (8.0 * (4.903325 - 0.791667))).epsilon(1e-4));
  CHECK(angles.rear == Approx(0.5 / (8.0 * (4.903325 + 0.791667))).epsilon(1e-4));
}

TEST_CASE("A climb takes load from the front tires as a drive does", "[slip_angle]")
{
  const control::ImuReading climb{ .lateral_acceleration = 1.0, .longitudinal_gravity = -2.0 };
  const control::ImuReading pull_away{ .longitudinal_acceleration = 2.0, .lateral_acceleration = 1.0 };

  CHECK(control::linear_slip_angles(truck_layout(), 8.0, climb).front
        == Approx(control::linear_slip_angles(truck_layout(), 8.0, pull_away).front));
}

TEST_CASE("The slip angle allowance holds only against the turn that the tires hold back", "[slip_angle]")
{
  control::SlipAngleAllowance allowance{ { .cornering_stiffness = 8.0, .axle_mismatch = 0.0 } };
  allowance.update(truck_layout(), { .longitudinal_acceleration = 2.0, .lateral_acceleration = 1.0 }, 4.0, 0.02);

  CHECK(allowance.yaw_rate(1.0) > 0.0);
  CHECK(allowance.yaw_rate(-1.0) == 0.0);
}

TEST_CASE("There is no slip angle allowance without a cornering stiffness", "[slip_angle]")
{
  control::SlipAngleAllowance allowance{ {} };
  allowance.update(truck_layout(), {}, 4.0, 0.02);
  allowance.update(truck_layout(), { .longitudinal_acceleration = 2.0, .lateral_acceleration = 1.0 }, 4.0, 0.02);

  CHECK(allowance.yaw_rate(1.0) == 0.0);
  CHECK(allowance.lateral_acceleration(1.0) == 0.0);
}

TEST_CASE("Ground estimator does not take the slip angles of a truck that pulls away on a side slope for a slide",
  "[ground_estimator][slip_angle]")
{
  auto estimator = truck_estimator();

  const auto record = drive(estimator, { .lateral_gravity = -0.98 }, pulls_away_on_a_side_slope());

  REQUIRE(std::isinf(record.slide_began));
  CHECK(std::isinf(record.slide_found));
  CHECK(record.least_grip == Approx(nominal_grip));
}

TEST_CASE("Ground estimator does not take front tires that are softer than the rear tires for a slide",
  "[ground_estimator][slip_angle]")
{
  auto estimator = truck_estimator();
  const Maneuver crosses_a_side_slope{
    .speed = 4.0, .drive = 0.0, .steering = [](double) { return 0.0075; }, .duration = 2.0
  };

  const auto record = drive(estimator, { .front_stiffness_share = 0.9, .lateral_gravity = -1.95 }, crosses_a_side_slope);

  REQUIRE(std::isinf(record.slide_began));
  CHECK(std::isinf(record.slide_found));
}

TEST_CASE("Ground estimator does not take the slip angles that build up at the start of a corner for a slide",
  "[ground_estimator][slip_angle]")
{
  auto estimator = truck_estimator();

  const auto record = drive(estimator, {}, steers_into_a_corner(comfortable_steering));

  REQUIRE(std::isinf(record.slide_began));
  CHECK(std::isinf(record.slide_found));
  CHECK(record.least_grip == Approx(nominal_grip));
}

TEST_CASE("Ground estimator finds the slide of a truck that steers into a corner on ice", "[ground_estimator][slip_angle]")
{
  auto estimator = truck_estimator();

  const auto record = drive(estimator, { .friction = ice }, steers_into_a_corner(hard_steering));

  REQUIRE(std::isfinite(record.slide_began));
  CHECK(record.slide_found <= record.slide_began + 0.1);
  // The front tires slide first, before the rear tires pass all that they can.
  CHECK(estimator.estimate().grip.value() > 0.5 * grip_on_ice);
  CHECK(estimator.estimate().grip.value() < 1.1 * grip_on_ice);
}

TEST_CASE("Ground estimator finds the slide of a truck that steers uphill on an icy side slope",
  "[ground_estimator][slip_angle]")
{
  auto estimator = truck_estimator();

  const auto record =
    drive(estimator, { .friction = ice, .lateral_gravity = -0.5 }, steers_into_a_corner(hard_steering));

  REQUIRE(std::isfinite(record.slide_began));
  CHECK(record.slide_found <= record.slide_began + 0.1);
  // The front tires slide first, before the rear tires pass all that they can.
  CHECK(estimator.estimate().grip.value() > 0.5 * grip_on_ice);
  CHECK(estimator.estimate().grip.value() < 1.1 * grip_on_ice);
}

TEST_CASE("Ground estimator takes no slip angle for a slide when the tires are softer or stiffer than stated",
  "[ground_estimator][slip_angle]")
{
  for (const double share : { 0.5, 1.5 }) {
    CAPTURE(share);
    const double stiffness = share * stated_stiffness;
    auto on_slope = truck_estimator();
    auto in_corner = truck_estimator();

    const auto slope =
      drive(on_slope, { .cornering_stiffness = stiffness, .lateral_gravity = -0.98 }, pulls_away_on_a_side_slope());
    const auto corner = drive(in_corner, { .cornering_stiffness = stiffness }, steers_into_a_corner(comfortable_steering));

    CHECK(std::isinf(slope.slide_found));
    CHECK(std::isinf(corner.slide_found));
  }
}

TEST_CASE("Ground estimator finds a slide on ice when the tires are softer or stiffer than stated",
  "[ground_estimator][slip_angle]")
{
  for (const double share : { 0.5, 1.5 }) {
    CAPTURE(share);
    auto estimator = truck_estimator();

    const auto record = drive(
      estimator, { .cornering_stiffness = share * stated_stiffness, .friction = ice }, steers_into_a_corner(hard_steering));

    REQUIRE(std::isfinite(record.slide_began));
    CHECK(record.slide_found <= record.slide_began + 0.1);
  }
}
