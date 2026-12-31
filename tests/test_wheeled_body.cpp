#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <array>
#include <cmath>
#include <numbers>
#include <string>
#include <vector>

#include "sim/wheeled_body.hpp"

using Catch::Approx;

namespace {
constexpr double g = control::standard_gravity;
constexpr double wheelbase = 2.7;
constexpr double dt = 0.01;

// Two axles, the center of mass halfway between them, and the IMU at the center of mass.
const sim::BodyGeometry geometry{ .center_of_mass = { 1.35, 0.0 }, .yaw_radius_squared = 1.7, .imu = { 1.35, 0.0 } };
const control::VehicleBody no_drag{ .mass = 1500.0, .rolling_resistance = 0.0, .drag_area = 0.0 };
const sim::TractionCurve tires{};
constexpr sim::TravelLimits forward_gear{ .max_speed = 30.0 };

struct Axle
{
  double steer{};
  double torque{};
  double mu{ 0.9 };
};

auto axles(const Axle& front, const Axle& rear) -> std::array<sim::WheelInput, 2>
{
  return { sim::WheelInput{ .position = { wheelbase, 0.0 },
             .steer = front.steer,
             .torque = front.torque,
             .load = 0.5 * g,
             .traction_coefficient = front.mu },
    sim::WheelInput{
      .position = { 0.0, 0.0 }, .steer = 0.0, .torque = rear.torque, .load = 0.5 * g, .traction_coefficient = rear.mu } };
}

auto moving_at(double speed) -> sim::WheeledBodyState
{
  return sim::make_wheeled_body_state({}, { .x = 0.0, .y = 0.0, .yaw = 0.0, .speed = speed }, 2);
}

auto run(sim::WheeledBodyState& state, const std::array<sim::WheelInput, 2>& wheels, int steps)
  -> sim::WheeledBodyStep
{
  sim::WheeledBodyStep last;
  for (int i = 0; i < steps; ++i) { last = sim::step_wheeled_body(state, wheels, geometry, {}, no_drag, tires, forward_gear, dt); }
  return last;
}

auto kinematic_yaw_rate(const sim::WheeledBodyState& state, double steer) -> double
{
  return sim::forward_speed(state, {}) * std::tan(steer) / wheelbase;
}
}// namespace

TEST_CASE("Wheeled body: a new body moves along its heading at the given speed, with its wheels rolling",
  "[wheeled_body]")
{
  const auto state = sim::make_wheeled_body_state(
    { .grade_east = 0.1 }, { .x = 2.0, .y = 3.0, .yaw = 0.5, .speed = 4.0 }, 2);
  const auto pose = sim::to_pose(state, { .grade_east = 0.1 });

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

  CHECK(sim::to_pose(state, {}).x == Approx(5.0));
  CHECK(sim::to_pose(state, {}).y == Approx(0.0).margin(1e-9));
  CHECK(state.yaw == Approx(0.0).margin(1e-9));
}

TEST_CASE("Wheeled body: with grip it turns at the kinematic yaw rate, and its rear axle does not slide sideways",
  "[wheeled_body]")
{
  auto state = moving_at(6.0);

  run(state, axles({ .steer = 0.2 }, {}), 200);

  CHECK(state.yaw_rate == Approx(kinematic_yaw_rate(state, 0.2)).epsilon(1e-6));
  CHECK(sim::lateral_slip(state, {}) == Approx(0.0).margin(1e-9));
}

TEST_CASE("Wheeled body: its IMU at the center of mass reads the cornering acceleration and the yaw rate",
  "[wheeled_body]")
{
  auto state = moving_at(6.0);

  const auto step = run(state, axles({ .steer = 0.2 }, {}), 200);

  const double speed = sim::forward_speed(state, {});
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
  CHECK(std::abs(sim::lateral_slip(state, {})) < 0.1);
  CHECK(sim::forward_speed(state, {}) > 9.0);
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
  CHECK(sim::lateral_slip(state, {}) < -0.1);// the rear swings out to the right of a left turn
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

  const double speed = sim::forward_speed(state, {});
  CHECK(step.drive == Approx(2.0));
  CHECK(state.wheels[1].speed > speed);
  CHECK(state.wheels[1].speed < 1.02 * speed);
}

TEST_CASE("Wheeled body: braking at rest does not move it backward", "[wheeled_body]")
{
  auto state = moving_at(0.0);

  run(state, axles({ .torque = -3.0 }, { .torque = -3.0 }), 50);

  CHECK(sim::forward_speed(state, {}) == Approx(0.0).margin(1e-12));
  CHECK(sim::to_pose(state, {}).x == Approx(0.0).margin(1e-12));
}

TEST_CASE("Wheeled body: the sum of its ground forces along the body includes the drive and the rolling resistance",
  "[wheeled_body]")
{
  auto state = moving_at(3.0);
  auto wheels = axles({ .torque = 1.0 }, { .torque = 1.0 });
  for (auto& wheel : wheels) { wheel.rolling_resistance = 0.02; }

  const auto step = sim::step_wheeled_body(state, wheels, geometry, {}, no_drag, tires, forward_gear, dt);

  CHECK(step.longitudinal_force == Approx(2.0 - 0.02 * g).epsilon(1e-3));
}

TEST_CASE("Wheeled body: held at rest on a grade by a drive too weak to climb it, it does not turn in place",
  "[wheeled_body]")
{
  const control::Terrain incline{ .grade_east = 0.1 };
  auto state = sim::make_wheeled_body_state(incline, { .x = 0.0, .y = 0.0, .yaw = 0.0, .speed = 0.0 }, 2);
  const auto wheels = axles({ .steer = -0.55, .torque = 0.1 }, { .torque = 0.1 });

  for (int i = 0; i < 500; ++i) {
    sim::step_wheeled_body(state, wheels, geometry, incline, no_drag, tires, forward_gear, dt);
  }

  CHECK(state.yaw == Approx(0.0).margin(1e-9));
  CHECK(sim::to_pose(state, incline).x == Approx(0.0).margin(1e-9));
  CHECK(state.yaw_rate == Approx(0.0).margin(1e-12));
}

TEST_CASE("Wheeled body: it reports the wheels that grip", "[wheeled_body][contact_mode]")
{
  auto state = moving_at(5.0);

  const auto step = run(state, axles({ .steer = 0.1 }, {}), 50);

  CHECK(step.contact_modes == std::vector{ sim::ContactMode::grips, sim::ContactMode::grips });
}

TEST_CASE("Wheeled body: it reports a front axle that slides across in a turn past its grip",
  "[wheeled_body][contact_mode]")
{
  auto state = moving_at(10.0);

  const auto step = run(state, axles({ .steer = 0.55, .mu = 0.1 }, { .mu = 0.1 }), 150);

  CHECK(step.contact_modes[0] == sim::ContactMode::slides);
  CHECK(step.contact_modes[1] == sim::ContactMode::grips);
}

TEST_CASE("Wheeled body: it reports an axle that locks its wheels under braking", "[wheeled_body][contact_mode]")
{
  auto state = moving_at(8.0);

  const auto step = run(state, axles({ .mu = 0.3 }, { .torque = -10.0, .mu = 0.3 }), 50);

  CHECK(step.contact_modes[1] == sim::ContactMode::locks);
}

TEST_CASE("Wheeled body: it reports an axle that spins its wheels under drive", "[wheeled_body][contact_mode]")
{
  auto state = moving_at(3.0);

  const auto step = run(state, axles({ .torque = 2.0, .mu = 0.1 }, { .torque = 2.0, .mu = 0.9 }), 50);

  CHECK(step.contact_modes[0] == sim::ContactMode::spins);
  CHECK(step.contact_modes[1] == sim::ContactMode::grips);
}

namespace {
// Two speed-held skid-steer sides 1 m apart, each with a contact at the front and at the rear of its 1 m ground patch
// (±L/4), and the center of mass at base_link between them.
const sim::BodyGeometry held_geometry{ .center_of_mass = { 0.0, 0.0 }, .yaw_radius_squared = 0.3, .imu = { 0.0, 0.0 } };

struct Side
{
  double speed{};
  double mu{ 0.9 };
};

auto sides(const Side& left, const Side& right) -> std::array<sim::WheelInput, 4>
{
  const auto contact = [](double x, double y, const Side& side) {
    return sim::WheelInput{
      .position = { x, y }, .load = 0.25 * g, .traction_coefficient = side.mu, .held_speed = side.speed
    };
  };
  return { contact(0.25, 0.5, left), contact(-0.25, 0.5, left), contact(0.25, -0.5, right), contact(-0.25, -0.5, right) };
}

auto held_body_at(double speed) -> sim::WheeledBodyState
{
  return sim::make_wheeled_body_state({}, { .x = 0.0, .y = 0.0, .yaw = 0.0, .speed = speed }, 4);
}

auto run_held_contacts(sim::WheeledBodyState& state,
  const std::array<sim::WheelInput, 4>& contacts,
  int steps,
  const control::Terrain& terrain = {}) -> sim::WheeledBodyStep
{
  sim::WheeledBodyStep last;
  for (int i = 0; i < steps; ++i) {
    last = sim::step_wheeled_body(state, contacts, held_geometry, terrain, no_drag, tires, forward_gear, dt);
  }
  return last;
}
}// namespace

TEST_CASE("Wheeled body: sides that grip carry the body at their speed, a little behind it", "[wheeled_body][held_contacts]")
{
  auto state = held_body_at(1.0);

  const auto step = run_held_contacts(state, sides({ .speed = 1.1 }, { .speed = 1.1 }), 100);

  CHECK(sim::forward_speed(state, {}) == Approx(1.1).margin(0.01));
  CHECK(sim::forward_speed(state, {}) <= 1.1);
  CHECK(state.wheels[0].speed == Approx(1.1));
  CHECK(step.contact_modes == std::vector(4, sim::ContactMode::grips));
}

TEST_CASE("Wheeled body: sides on ice run ahead of the ground, and it reports them as spinning",
  "[wheeled_body][held_contacts][contact_mode]")
{
  auto state = held_body_at(0.0);

  const auto step = run_held_contacts(state, sides({ .speed = 2.0, .mu = 0.1 }, { .speed = 2.0, .mu = 0.1 }), 50);

  CHECK(sim::forward_speed(state, {}) < 1.0);
  CHECK(sim::forward_speed(state, {}) > 0.2);
  CHECK(step.contact_modes == std::vector(4, sim::ContactMode::spins));
}

TEST_CASE("Wheeled body: sides that run in opposite directions pivot it in place, slower than they ask, as the "
          "side ends scrub sideways",
  "[wheeled_body][held_contacts]")
{
  auto state = held_body_at(0.0);

  const auto step = run_held_contacts(state, sides({ .speed = -0.5 }, { .speed = 0.5 }), 100);

  CHECK(state.yaw > 0.3);
  CHECK(state.yaw < 1.0);
  CHECK(std::hypot(state.position.x(), state.position.y()) < 0.01);
  CHECK(state.wheels[0].speed == Approx(-0.5));
  CHECK(step.contact_modes[0] != sim::ContactMode::grips);
}

TEST_CASE("Wheeled body: on a side slope the sides grip, and the body moves down the slope at a small slip angle",
  "[wheeled_body][held_contacts]")
{
  const control::Terrain side_slope{ .grade_north = 0.2 };
  auto state = sim::make_wheeled_body_state(side_slope, { .x = 0.0, .y = 0.0, .yaw = 0.0, .speed = 1.0 }, 4);

  const auto step = run_held_contacts(state, sides({ .speed = 1.0, .mu = 0.9 }, { .speed = 1.0, .mu = 0.3 }), 20, side_slope);

  CHECK(step.contact_modes == std::vector(4, sim::ContactMode::grips));
  CHECK(sim::lateral_slip(state, side_slope) < 0.0);
  CHECK(sim::lateral_slip(state, side_slope) > -0.05);
}

TEST_CASE("Wheeled body: at rest on a side slope the sides hold it with no slip", "[wheeled_body][held_contacts]")
{
  const control::Terrain side_slope{ .grade_north = 0.2 };
  auto state = sim::make_wheeled_body_state(side_slope, { .x = 0.0, .y = 0.0, .yaw = 0.0, .speed = 0.0 }, 4);

  run_held_contacts(state, sides({ .speed = 0.0 }, { .speed = 0.0 }), 300, side_slope);

  CHECK(state.position.y() == Approx(0.0).margin(1e-9));
  CHECK(state.position.x() == Approx(0.0).margin(1e-9));
}

namespace {
auto with_motors(std::array<sim::WheelInput, 4> contacts, const sim::MotorLimits& motor)
  -> std::array<sim::WheelInput, 4>
{
  for (auto& contact : contacts) { contact.motor = motor; }
  return contacts;
}
}// namespace

TEST_CASE("Wheeled body: a side whose motor cannot hold its speed passes the motor's force and runs at the slip of "
          "that force",
  "[wheeled_body][held_contacts][motor]")
{
  auto state = held_body_at(1.0);
  const auto contacts = with_motors(sides({ .speed = 3.0 }, { .speed = 3.0 }), { .forward = 0.5, .backward = 3.0 });

  const auto step = run_held_contacts(state, contacts, 1);

  CHECK(step.drive == Approx(4 * 0.5));
  CHECK(state.wheels[0].speed > sim::forward_speed(state, {}));
  CHECK(state.wheels[0].speed < 1.1);
  CHECK(step.contact_modes == std::vector(4, sim::ContactMode::grips));
}

TEST_CASE("Wheeled body: a side whose motor cannot brake it to its speed passes the motor's braking force",
  "[wheeled_body][held_contacts][motor]")
{
  auto state = held_body_at(3.0);
  const auto contacts = with_motors(sides({ .speed = 0.0 }, { .speed = 0.0 }), { .forward = 3.0, .backward = 0.5 });

  const auto step = run_held_contacts(state, contacts, 1);

  CHECK(step.drive == Approx(-4 * 0.5));
  CHECK(state.wheels[0].speed < sim::forward_speed(state, {}));
  CHECK(state.wheels[0].speed > 2.9);
}

TEST_CASE("Wheeled body: a side whose motor can hold its speed runs at its speed", "[wheeled_body][held_contacts][motor]")
{
  auto state = held_body_at(1.0);
  const auto contacts = with_motors(sides({ .speed = 1.05 }, { .speed = 1.05 }), { .forward = 2.0, .backward = 2.0 });

  run_held_contacts(state, contacts, 1);

  CHECK(state.wheels[0].speed == Approx(1.05));
}

TEST_CASE("Wheeled body: a side whose motor is weaker than the ice spins at its speed", "[wheeled_body][held_contacts][motor]")
{
  auto state = held_body_at(0.0);
  const auto contacts =
    with_motors(sides({ .speed = 2.0, .mu = 0.1 }, { .speed = 2.0, .mu = 0.1 }), { .forward = 2.0, .backward = 2.0 });

  const auto step = run_held_contacts(state, contacts, 50);

  CHECK(state.wheels[0].speed == Approx(2.0));
  CHECK(step.contact_modes == std::vector(4, sim::ContactMode::spins));
}

TEST_CASE("Wheeled body: the sum of its ground forces across the body holds it on a side slope", "[wheeled_body][held_contacts]")
{
  const control::Terrain side_slope{ .grade_north = 0.2 };
  auto state = sim::make_wheeled_body_state(side_slope, { .x = 0.0, .y = 0.0, .yaw = 0.0, .speed = 1.0 }, 4);

  const auto step = run_held_contacts(state, sides({ .speed = 1.0 }, { .speed = 1.0 }), 20, side_slope);

  CHECK(step.lateral_force == Approx(g * 0.2 / std::sqrt(1.04)).epsilon(1e-3));
}

namespace {
// Slip of a wheel as a fraction of the ground speed.
auto slip_ratio(const sim::WheeledBodyState& state, std::size_t wheel) -> double
{
  return state.wheels[wheel].speed / sim::forward_speed(state, {}) - 1.0;
}

auto sliding_sideways(double speed, double slide) -> sim::WheeledBodyState
{
  auto state = moving_at(speed);
  state.velocity.y() = slide;
  return state;
}
}// namespace

TEST_CASE("Wheeled body: drive accelerates it along the surface, net of gravity on a grade", "[wheeled_body][tire]")
{
  const control::Terrain incline{ .grade_east = 0.1 };
  auto state = sim::make_wheeled_body_state(incline, { .speed = 2.0 }, 2);

  sim::WheeledBodyStep step;
  for (int i = 0; i < 100; ++i) {
    step = sim::step_wheeled_body(state, axles({ .torque = 1.0 }, { .torque = 1.0 }), geometry, incline, no_drag, tires, forward_gear, dt);
  }

  const double gravity_along = g * 0.1 / std::sqrt(1.01);
  CHECK(step.net_acceleration == Approx(2.0 - gravity_along).epsilon(1e-3));
  CHECK(step.imu.longitudinal_acceleration == Approx(2.0 - gravity_along).epsilon(1e-3));
}

TEST_CASE("Wheeled body: below the grip a driven tire slips by a ratio that grows faster than the drive near the grip",
  "[wheeled_body][tire]")
{
  const double grip = 0.15 * g;
  auto lightly = moving_at(5.0);
  auto hard = moving_at(5.0);

  run(lightly, axles({ .torque = 0.125 * grip, .mu = 0.15 }, { .torque = 0.125 * grip, .mu = 0.15 }), 50);
  run(hard, axles({ .torque = 0.45 * grip, .mu = 0.15 }, { .torque = 0.45 * grip, .mu = 0.15 }), 50);

  CHECK(slip_ratio(lightly, 0) > 0.0);
  CHECK(slip_ratio(hard, 0) > 1.3 * (0.9 / 0.25) * slip_ratio(lightly, 0));// a linear tire slips 3.6 times as much
  CHECK_FALSE(hard.wheels[0].slipping);
}

TEST_CASE("Wheeled body: a light drive slips a tire by the same ratio on any ground: its stiffness, not the grip, sets "
          "the slip",
  "[wheeled_body][tire]")
{
  auto on_dry = moving_at(5.0);
  auto on_ice = moving_at(5.0);

  run(on_dry, axles({ .torque = 0.1 }, { .torque = 0.1 }), 50);
  run(on_ice, axles({ .torque = 0.1, .mu = 0.15 }, { .torque = 0.1, .mu = 0.15 }), 50);

  CHECK(slip_ratio(on_dry, 0) > 0.0);
  CHECK(slip_ratio(on_ice, 0) == Approx(slip_ratio(on_dry, 0)).epsilon(0.1));
}

TEST_CASE("Wheeled body: a braking tire turns slower than the ground and grips", "[wheeled_body][tire]")
{
  auto state = moving_at(5.0);

  const auto step = run(state, axles({ .torque = -1.0 }, { .torque = -1.0 }), 20);

  CHECK(state.wheels[0].speed < sim::forward_speed(state, {}));
  CHECK(step.contact_modes[0] == sim::ContactMode::grips);
}

TEST_CASE("Wheeled body: drive past the grip spins the wheels ahead of the ground and drives with less than the peak "
          "grip",
  "[wheeled_body][tire]")
{
  const double grip = 0.1 * g;
  auto state = moving_at(3.0);

  const auto step = run(state, axles({ .torque = 1.5, .mu = 0.1 }, { .torque = 1.5, .mu = 0.1 }), 100);

  CHECK(state.wheels[0].speed > sim::forward_speed(state, {}) + 1.0);
  CHECK(step.drive >= tires.sliding_fraction * grip - 1e-9);
  CHECK(step.drive < 0.95 * grip);
}

TEST_CASE("Wheeled body: spinning wheels grip again when the drive eases", "[wheeled_body][tire]")
{
  auto state = moving_at(3.0);
  run(state, axles({ .torque = 1.5, .mu = 0.1 }, { .torque = 1.5, .mu = 0.1 }), 30);

  const auto step = run(state, axles({ .mu = 0.1 }, { .mu = 0.1 }), 200);

  CHECK(state.wheels[0].speed == Approx(sim::forward_speed(state, {})).margin(1e-6));
  CHECK(step.contact_modes[0] == sim::ContactMode::grips);
}

TEST_CASE("Wheeled body: grip to spare stops a sideways slide", "[wheeled_body][tire]")
{
  auto state = sliding_sideways(2.0, 1.0);

  run(state, axles({}, {}), 50);

  CHECK(sim::lateral_slip(state, {}) == Approx(0.0).margin(1e-6));
  CHECK(sim::forward_speed(state, {}) == Approx(2.0).epsilon(1e-3));
}

TEST_CASE("Wheeled body: hard braking on ice locks the wheels and leaves little grip to turn with", "[wheeled_body][tire]")
{
  const double grip = 0.1 * g;
  auto state = moving_at(8.0);

  const auto step = run(state, axles({ .steer = 0.1, .torque = -2.5, .mu = 0.1 }, { .torque = -2.5, .mu = 0.1 }), 30);

  CHECK(state.wheels[0].speed == Approx(0.0).margin(1e-9));
  CHECK(std::abs(step.imu.lateral_acceleration) < 0.25 * grip);
}

TEST_CASE("Wheeled body: a slick side slope slides it downhill, and a grippy one holds it on the contour",
  "[wheeled_body][tire]")
{
  const control::Terrain rising_north{ .grade_north = 0.3 };
  auto slick = sim::make_wheeled_body_state(rising_north, { .speed = 2.0 }, 2);
  auto held = sim::make_wheeled_body_state(rising_north, { .speed = 2.0 }, 2);

  sim::WheeledBodyStep held_step;
  for (int i = 0; i < 200; ++i) {
    sim::step_wheeled_body(slick, axles({ .mu = 0.1 }, { .mu = 0.1 }), geometry, rising_north, no_drag, tires, forward_gear, dt);
    held_step = sim::step_wheeled_body(held, axles({}, {}), geometry, rising_north, no_drag, tires, forward_gear, dt);
  }

  CHECK(slick.position.y() < -0.3);
  CHECK(held.position.y() == Approx(0.0).margin(1e-6));
  CHECK(held_step.imu.lateral_gravity == Approx(-g * 0.3 / std::sqrt(1.09)));
}

TEST_CASE("Wheeled body: rolling resistance scales with the wheel load", "[wheeled_body][tire]")
{
  auto full = moving_at(3.0);
  auto half = moving_at(3.0);
  auto full_load = axles({}, {});
  auto half_load = axles({}, {});
  for (auto& wheel : full_load) { wheel.rolling_resistance = 0.1; }
  for (auto& wheel : half_load) {
    wheel.rolling_resistance = 0.1;
    wheel.load *= 0.5;
  }

  const auto full_step = sim::step_wheeled_body(full, full_load, geometry, {}, no_drag, tires, forward_gear, dt);
  const auto half_step = sim::step_wheeled_body(half, half_load, geometry, {}, no_drag, tires, forward_gear, dt);

  CHECK(full_step.longitudinal_force == Approx(-0.1 * g).epsilon(1e-3));
  CHECK(half_step.longitudinal_force == Approx(-0.05 * g).epsilon(1e-3));
}

TEST_CASE("Wheeled body: braking at the edge of the grip never pushes it forward", "[wheeled_body][tire]")
{
  const double grip = 0.1 * g;
  auto state = moving_at(6.0);

  double most_forward_drive = -grip;
  for (int i = 0; i < 50; ++i) {
    const auto step = sim::step_wheeled_body(state,
      axles({ .torque = -0.51 * grip, .mu = 0.1 }, { .torque = -0.51 * grip, .mu = 0.1 }),
      geometry,
      {},
      no_drag,
      tires,
      forward_gear,
      dt);
    most_forward_drive = std::max(most_forward_drive, step.drive);
  }

  CHECK(most_forward_drive <= 0.0);
}

TEST_CASE("Wheeled body: a tire that starts to slide passes its full grip until its slip passes the peak",
  "[wheeled_body][tire]")
{
  const double grip = 0.15 * g;
  auto state = moving_at(6.0);
  run(state, axles({ .torque = -0.45 * grip, .mu = 0.15 }, { .torque = -0.45 * grip, .mu = 0.15 }), 1);

  const auto step = run(state, axles({ .torque = -0.525 * grip, .mu = 0.15 }, { .torque = -0.525 * grip, .mu = 0.15 }), 1);

  CHECK(step.drive == Approx(-grip).epsilon(0.01));
}

TEST_CASE("Wheeled body: wheels on a body that slides sideways pass the drive asked of them, and roll, not lock",
  "[wheeled_body][tire]")
{
  auto state = sliding_sideways(5.0, 2.0);

  const auto step = run(state, axles({ .torque = -0.5 }, { .torque = -0.5 }), 1);

  CHECK(step.drive == Approx(-1.0).epsilon(1e-6));
  CHECK(step.contact_modes[0] != sim::ContactMode::locks);
  CHECK(state.wheels[0].speed > 4.0);
}

TEST_CASE("Wheeled body: wheels with no drive on a body that slides sideways neither brake nor drive it",
  "[wheeled_body][tire]")
{
  auto state = sliding_sideways(5.0, 2.0);
  for (auto& wheel : state.wheels) { wheel.speed = 4.8; }// a slip that braking left

  double largest_drive = 0.0;
  for (int i = 0; i < 20; ++i) {
    const auto step = run(state, axles({}, {}), 1);
    largest_drive = std::max(largest_drive, std::abs(step.drive));
  }

  CHECK(largest_drive < 1e-6);
}

TEST_CASE("Wheeled body: the IMU reads the pull of a grade along the body from the attitude", "[wheeled_body]")
{
  // Heading east up a 30% grade: gravity pulls back along the body.
  const control::Terrain rising_east{ .grade_east = 0.3 };
  auto state = sim::make_wheeled_body_state(rising_east, { .speed = 2.0 }, 2);

  const auto step = sim::step_wheeled_body(state, axles({}, {}), geometry, rising_east, no_drag, tires, forward_gear, dt);

  CHECK(step.imu.longitudinal_gravity == Approx(-g * 0.3 / std::sqrt(1.09)));
  CHECK(step.imu.lateral_gravity == Approx(0.0).margin(1e-9));
}

namespace {
struct ReverseDrive
{
  std::string name;
  double speed{};// at the start, along the travel
  // Along the travel.
  double front_torque{};
  double rear_torque{};
  double steer{};
  double mu{ 0.9 };
};
}// namespace

TEST_CASE("Wheeled body: in reverse it moves as a body with its axles the other way round moves forward",
  "[wheeled_body][reverse]")
{
  const auto drive = GENERATE(ReverseDrive{ .name = "drive", .front_torque = 0.6, .rear_torque = 0.6, .steer = 0.1 },
    ReverseDrive{ .name = "drive on ice", .front_torque = 2.0, .rear_torque = 2.0, .steer = 0.3, .mu = 0.1 },
    ReverseDrive{ .name = "coast", .speed = 4.0, .steer = 0.3 },
    ReverseDrive{ .name = "slide in a turn", .speed = 6.0, .steer = 0.5, .mu = 0.2 },
    ReverseDrive{ .name = "brake to rest", .speed = 3.0, .front_torque = -2.0, .rear_torque = -1.5, .steer = 0.2 },
    ReverseDrive{ .name = "lock", .speed = 6.0, .front_torque = -3.0, .rear_torque = -3.0, .steer = 0.2, .mu = 0.3 },
    ReverseDrive{ .name = "hold", .front_torque = -3.0, .rear_torque = -3.0, .steer = 0.2 });
  CAPTURE(drive.name);
  const control::Terrain slope{ .grade_east = 0.12, .grade_north = -0.05 };
  const sim::TravelLimits reverse_gear{ .direction = sim::TravelDirection::reverse, .max_speed = 30.0 };

  auto wheels = axles({ .steer = drive.steer, .torque = -drive.front_torque, .mu = drive.mu },
    { .torque = -drive.rear_torque, .mu = drive.mu });
  auto turned_wheels = axles({ .steer = drive.steer, .torque = drive.front_torque, .mu = drive.mu },
    { .torque = drive.rear_torque, .mu = drive.mu });
  auto turned_geometry = geometry;
  turned_geometry.center_of_mass *= -1.0;
  turned_geometry.imu *= -1.0;
  for (auto& wheel : turned_wheels) { wheel.position *= -1.0; }
  for (auto* set : { &wheels, &turned_wheels }) {
    for (auto& wheel : *set) { wheel.rolling_resistance = 0.02; }
  }
  auto backward = sim::make_wheeled_body_state(slope, { .yaw = 0.4, .speed = -drive.speed }, 2);
  auto forward = sim::make_wheeled_body_state(slope, { .yaw = 0.4 + std::numbers::pi, .speed = drive.speed }, 2);

  sim::WheeledBodyStep back_step;
  sim::WheeledBodyStep forth_step;
  for (int i = 0; i < 300; ++i) {
    back_step = sim::step_wheeled_body(backward, wheels, geometry, slope, no_drag, tires, reverse_gear, dt);
    forth_step =
      sim::step_wheeled_body(forward, turned_wheels, turned_geometry, slope, no_drag, tires, forward_gear, dt);
  }

  const auto back = sim::to_pose(backward, slope);
  const auto forth = sim::to_pose(forward, slope);
  CHECK(back.x == Approx(forth.x).margin(1e-6));
  CHECK(back.y == Approx(forth.y).margin(1e-6));
  CHECK(back.yaw == Approx(forth.yaw - std::numbers::pi).margin(1e-6));
  CHECK(back.speed == Approx(-forth.speed).margin(1e-6));
  CHECK(back_step.imu.longitudinal_acceleration == Approx(-forth_step.imu.longitudinal_acceleration).margin(1e-5));
  CHECK(back_step.imu.lateral_acceleration == Approx(-forth_step.imu.lateral_acceleration).margin(1e-5));
  CHECK(back_step.imu.yaw_rate == Approx(forth_step.imu.yaw_rate).margin(1e-6));
  CHECK(back_step.contact_modes == forth_step.contact_modes);
  for (std::size_t i = 0; i < 2; ++i) {
    CHECK(backward.wheels[i].speed == Approx(-forward.wheels[i].speed).margin(1e-6));
  }
}
