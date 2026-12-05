#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <array>
#include <cmath>
#include <vector>

#include "control/wheeled_body.hpp"

using Catch::Approx;

namespace {
constexpr double g = control::standard_gravity;
constexpr double wheelbase = 2.7;
constexpr double dt = 0.01;

// Two axles, the center of mass halfway between them, and the IMU at the center of mass.
const control::BodyGeometry geometry{ .center_of_mass = { 1.35, 0.0 }, .yaw_radius_squared = 1.7, .imu = { 1.35, 0.0 } };
const control::VehicleBody no_drag{ .mass = 1500.0, .rolling_resistance = 0.0, .drag_area = 0.0 };
const control::TractionCurve tires{};

struct Axle
{
  double steer{};
  double torque{};
  double mu{ 0.9 };
};

auto axles(const Axle& front, const Axle& rear) -> std::array<control::WheelInput, 2>
{
  return { control::WheelInput{ .position = { wheelbase, 0.0 },
             .steer = front.steer,
             .torque = front.torque,
             .load = 0.5 * g,
             .traction_coefficient = front.mu },
    control::WheelInput{
      .position = { 0.0, 0.0 }, .steer = 0.0, .torque = rear.torque, .load = 0.5 * g, .traction_coefficient = rear.mu } };
}

auto moving_at(double speed) -> control::WheeledBodyState
{
  return control::make_wheeled_body_state({}, { .x = 0.0, .y = 0.0, .yaw = 0.0, .speed = speed }, 2);
}

auto run(control::WheeledBodyState& state, const std::array<control::WheelInput, 2>& wheels, int steps)
  -> control::WheeledBodyStep
{
  control::WheeledBodyStep last;
  for (int i = 0; i < steps; ++i) { last = control::step_wheeled_body(state, wheels, geometry, {}, no_drag, tires, 30.0, dt); }
  return last;
}

auto kinematic_yaw_rate(const control::WheeledBodyState& state, double steer) -> double
{
  return control::forward_speed(state, {}) * std::tan(steer) / wheelbase;
}
}// namespace

TEST_CASE("Wheeled body: a new body moves along its heading at the given speed, with its wheels rolling",
  "[wheeled_body]")
{
  const auto state = control::make_wheeled_body_state(
    { .grade_east = 0.1 }, { .x = 2.0, .y = 3.0, .yaw = 0.5, .speed = 4.0 }, 2);
  const auto pose = control::to_pose(state, { .grade_east = 0.1 });

  CHECK(pose.x == Approx(2.0));
  CHECK(pose.y == Approx(3.0));
  CHECK(pose.yaw == Approx(0.5));
  CHECK(pose.speed == Approx(4.0));
  CHECK(state.wheels.size() == 2);
  CHECK(state.wheels[0].speed == Approx(4.0));
  CHECK(state.yaw_rate == Approx(0.0));
}

TEST_CASE("Wheeled body: with no steering and no torque it coasts straight on", "[wheeled_body]")
{
  auto state = moving_at(5.0);

  run(state, axles({}, {}), 100);

  CHECK(control::to_pose(state, {}).x == Approx(5.0));
  CHECK(control::to_pose(state, {}).y == Approx(0.0).margin(1e-9));
  CHECK(state.yaw == Approx(0.0).margin(1e-9));
}

TEST_CASE("Wheeled body: with grip it turns at the kinematic yaw rate, and its rear axle does not slide sideways",
  "[wheeled_body]")
{
  auto state = moving_at(6.0);

  run(state, axles({ .steer = 0.2 }, {}), 200);

  CHECK(state.yaw_rate == Approx(kinematic_yaw_rate(state, 0.2)).epsilon(1e-6));
  CHECK(control::lateral_slip(state, {}) == Approx(0.0).margin(1e-9));
}

TEST_CASE("Wheeled body: its IMU at the center of mass reads the cornering acceleration and the yaw rate",
  "[wheeled_body]")
{
  auto state = moving_at(6.0);

  const auto step = run(state, axles({ .steer = 0.2 }, {}), 200);

  const double speed = control::forward_speed(state, {});
  CHECK(step.imu.yaw_rate == Approx(state.yaw_rate));
  CHECK(step.imu.lateral_acceleration == Approx(speed * state.yaw_rate).epsilon(1e-3));
}

TEST_CASE("Wheeled body: a front axle that cannot carry the turn slides, and the body turns less than its steering "
          "asks",
  "[wheeled_body]")
{
  auto state = moving_at(10.0);

  const auto step = run(state, axles({ .steer = 0.55, .mu = 0.1 }, { .mu = 0.1 }), 150);

  const double front_grip = 0.1 * 0.5 * g;
  CHECK(std::hypot(step.tire_forces[0].drive, step.tire_forces[0].lateral) <= front_grip + 1e-9);
  CHECK(state.yaw_rate < 0.5 * kinematic_yaw_rate(state, 0.55));
  CHECK(std::abs(control::lateral_slip(state, {})) < 0.1);
  CHECK(control::forward_speed(state, {}) > 9.0);
}

TEST_CASE("Wheeled body: a locked rear axle in a turn slides out, and the body turns more than its steering asks",
  "[wheeled_body]")
{
  auto state = moving_at(8.0);
  run(state, axles({ .steer = 0.1, .mu = 0.3 }, { .mu = 0.3 }), 100);
  CHECK(state.yaw_rate == Approx(kinematic_yaw_rate(state, 0.1)).epsilon(1e-3));

  run(state, axles({ .steer = 0.1, .mu = 0.3 }, { .torque = -10.0, .mu = 0.3 }), 50);

  CHECK(state.wheels[1].speed == Approx(0.0).margin(1e-9));
  CHECK(state.yaw_rate > 1.2 * kinematic_yaw_rate(state, 0.1));
  CHECK(control::lateral_slip(state, {}) < -0.1);// the rear swings out to the right of a left turn
}

TEST_CASE("Wheeled body: a rear axle that spins its wheels in a turn slides out, and the body turns more than its "
          "steering asks",
  "[wheeled_body]")
{
  auto state = moving_at(8.0);
  run(state, axles({ .steer = 0.1, .mu = 0.3 }, { .mu = 0.3 }), 100);

  run(state, axles({ .steer = 0.1, .mu = 0.3 }, { .torque = 10.0, .mu = 0.3 }), 50);

  CHECK(state.wheels[1].slipping);
  CHECK(state.yaw_rate > 1.2 * kinematic_yaw_rate(state, 0.1));
}

TEST_CASE("Wheeled body: a front axle that spins its wheels on ice pushes straight on", "[wheeled_body]")
{
  auto state = moving_at(5.0);

  run(state, axles({ .steer = 0.2, .torque = 5.0, .mu = 0.1 }, { .mu = 0.1 }), 100);

  CHECK(state.wheels[0].slipping);
  CHECK(state.yaw_rate < 0.5 * kinematic_yaw_rate(state, 0.2));
}

TEST_CASE("Wheeled body: an axle on ice spins its wheels while the axle on dry ground grips with its drive",
  "[wheeled_body]")
{
  auto state = moving_at(3.0);

  const auto step = run(state, axles({ .torque = 2.0, .mu = 0.1 }, { .torque = 2.0, .mu = 0.9 }), 50);

  CHECK(state.wheels[0].slipping);
  CHECK_FALSE(state.wheels[1].slipping);
  CHECK(step.tire_forces[1].drive == Approx(2.0));
  CHECK(step.tire_forces[0].drive < 0.1 * 0.5 * g + 1e-9);
}

TEST_CASE("Wheeled body: its gripping wheels turn a little ahead of the ground under drive", "[wheeled_body]")
{
  auto state = moving_at(3.0);

  const auto step = run(state, axles({ .torque = 1.0 }, { .torque = 1.0 }), 50);

  const double speed = control::forward_speed(state, {});
  CHECK(step.drive == Approx(2.0));
  CHECK(state.wheels[1].speed > speed);
  CHECK(state.wheels[1].speed < 1.02 * speed);
}

TEST_CASE("Wheeled body: braking at rest does not move it backward", "[wheeled_body]")
{
  auto state = moving_at(0.0);

  run(state, axles({ .torque = -3.0 }, { .torque = -3.0 }), 50);

  CHECK(control::forward_speed(state, {}) == Approx(0.0).margin(1e-12));
  CHECK(control::to_pose(state, {}).x == Approx(0.0).margin(1e-12));
}

TEST_CASE("Wheeled body: the sum of its ground forces along the body includes the drive and the rolling resistance",
  "[wheeled_body]")
{
  auto state = moving_at(3.0);
  auto wheels = axles({ .torque = 1.0 }, { .torque = 1.0 });
  for (auto& wheel : wheels) { wheel.rolling_resistance = 0.02; }

  const auto step = control::step_wheeled_body(state, wheels, geometry, {}, no_drag, tires, 30.0, dt);

  CHECK(step.longitudinal_force == Approx(2.0 - 0.02 * g).epsilon(1e-3));
}

TEST_CASE("Wheeled body: held at rest on a grade by a drive too weak to climb it, it does not turn in place",
  "[wheeled_body]")
{
  const control::Terrain incline{ .grade_east = 0.1 };
  auto state = control::make_wheeled_body_state(incline, { .x = 0.0, .y = 0.0, .yaw = 0.0, .speed = 0.0 }, 2);
  const auto wheels = axles({ .steer = -0.55, .torque = 0.1 }, { .torque = 0.1 });

  for (int i = 0; i < 500; ++i) {
    control::step_wheeled_body(state, wheels, geometry, incline, no_drag, tires, 30.0, dt);
  }

  CHECK(state.yaw == Approx(0.0).margin(1e-9));
  CHECK(control::to_pose(state, incline).x == Approx(0.0).margin(1e-9));
  CHECK(state.yaw_rate == Approx(0.0).margin(1e-12));
}

TEST_CASE("Wheeled body: it reports the wheels that grip", "[wheeled_body][contact_mode]")
{
  auto state = moving_at(5.0);

  const auto step = run(state, axles({ .steer = 0.1 }, {}), 50);

  CHECK(step.contact_modes == std::vector{ control::ContactMode::grips, control::ContactMode::grips });
}

TEST_CASE("Wheeled body: it reports a front axle that slides across in a turn past its grip",
  "[wheeled_body][contact_mode]")
{
  auto state = moving_at(10.0);

  const auto step = run(state, axles({ .steer = 0.55, .mu = 0.1 }, { .mu = 0.1 }), 150);

  CHECK(step.contact_modes[0] == control::ContactMode::slides);
  CHECK(step.contact_modes[1] == control::ContactMode::grips);
}

TEST_CASE("Wheeled body: it reports an axle that locks its wheels under braking", "[wheeled_body][contact_mode]")
{
  auto state = moving_at(8.0);

  const auto step = run(state, axles({ .mu = 0.3 }, { .torque = -10.0, .mu = 0.3 }), 50);

  CHECK(step.contact_modes[1] == control::ContactMode::locks);
}

TEST_CASE("Wheeled body: it reports an axle that spins its wheels under drive", "[wheeled_body][contact_mode]")
{
  auto state = moving_at(3.0);

  const auto step = run(state, axles({ .torque = 2.0, .mu = 0.1 }, { .torque = 2.0, .mu = 0.9 }), 50);

  CHECK(step.contact_modes[0] == control::ContactMode::spins);
  CHECK(step.contact_modes[1] == control::ContactMode::grips);
}
