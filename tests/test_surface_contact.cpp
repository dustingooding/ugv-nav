#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <numbers>

#include "control/surface_contact.hpp"

using Catch::Approx;

namespace {
constexpr double dt = 0.01;
const control::VehicleBody grippy{ .mass = 1000.0,
  .rolling_resistance = 0.0,
  .drag_area = 0.0,
  .traction_coefficient = 0.9,
  .max_drive_power = 1e9 };
const control::TractionCurve wheels{};

auto run(control::ContactState& state,
  const control::ContactInput& input,
  const control::Terrain& terrain,
  const control::VehicleBody& body,
  double seconds) -> control::ContactStep
{
  control::ContactStep last{};
  for (int i = 0; i < static_cast<int>(seconds / dt); ++i) {
    last = control::step_contact(state, input, terrain, body, wheels, 20.0, dt);
  }
  return last;
}
}// namespace

TEST_CASE("The contact frame lies in the surface, forward along the heading and left of it", "[contact]")
{
  const control::Terrain uphill_east{ .grade_east = 0.5 };

  const auto frame = control::contact_frame(uphill_east, 0.0, 0.0, 0.0);

  CHECK(frame.normal.dot(frame.forward) == Approx(0.0).margin(1e-12));
  CHECK(frame.normal.dot(frame.left) == Approx(0.0).margin(1e-12));
  CHECK(frame.forward.z() == Approx(0.5 / std::sqrt(1.25)));// climbing the grade
  CHECK(frame.left.y() == Approx(1.0));
}

TEST_CASE("A contact state starts on the surface, moving along its heading at the given speed", "[contact]")
{
  const control::Terrain uphill_east{ .grade_east = 0.2 };

  const auto state = control::make_contact_state(uphill_east, { .x = 10.0, .y = 0.0, .yaw = 0.0, .speed = 3.0 });

  CHECK(state.position.z() == Approx(2.0));
  CHECK(control::forward_speed(state, uphill_east) == Approx(3.0));
  CHECK(control::to_pose(state, uphill_east).speed == Approx(3.0));
}

TEST_CASE("Drive accelerates the mass along the surface, net of gravity on a grade", "[contact]")
{
  const control::Terrain uphill_east{ .grade_east = 0.1 };
  auto state = control::make_contact_state(uphill_east, { .speed = 2.0 });

  const auto step = run(state, { .drive = 2.0 }, uphill_east, grippy, 1.0);

  const double gravity_along = control::standard_gravity * 0.1 / std::sqrt(1.01);
  CHECK(step.net_acceleration == Approx(2.0 - gravity_along).epsilon(1e-6));
  CHECK(step.imu.longitudinal_acceleration == Approx(2.0 - gravity_along).epsilon(1e-6));
}

TEST_CASE("The ground transmits no more drive than the friction cone allows", "[contact]")
{
  auto ice = grippy;
  ice.traction_coefficient = 0.1;
  auto state = control::make_contact_state({}, { .speed = 2.0 });

  const auto step = run(state, { .drive = 5.0 }, {}, ice, 0.5);

  CHECK(step.drive <= 0.1 * control::standard_gravity + 1e-9);
}

TEST_CASE("With grip the velocity follows the heading through a turn", "[contact]")
{
  auto state = control::make_contact_state({}, { .speed = 5.0 });

  const auto step = run(state, { .drive = 0.0, .yaw_rate = 0.2 }, {}, grippy, 2.0);

  CHECK(control::lateral_slip(state, {}) == Approx(0.0).margin(1e-9));
  CHECK(step.imu.lateral_acceleration == Approx(5.0 * 0.2).epsilon(1e-3));
  CHECK(step.imu.yaw_rate == Approx(0.2));
}

TEST_CASE("Turning harder than the grip allows slides the mass wide of its heading", "[contact]")
{
  auto ice = grippy;
  ice.traction_coefficient = 0.1;
  auto state = control::make_contact_state({}, { .speed = 8.0 });

  const auto step = run(state, { .drive = 0.0, .yaw_rate = 0.5 }, {}, ice, 1.5);

  const double grip = 0.1 * control::standard_gravity;
  CHECK(control::lateral_slip(state, {}) < -0.5);// sliding toward the outside (right) of a left turn
  CHECK(step.imu.lateral_acceleration >= wheels.sliding_fraction * grip - 1e-9);
  CHECK(step.imu.lateral_acceleration < grip);// past the peak, a sliding tyre grips less
}

TEST_CASE("Steered wheels past the grip understeer: the heading turns only as fast as the velocity can", "[contact]")
{
  auto ice = grippy;
  ice.traction_coefficient = 0.1;
  auto state = control::make_contact_state({}, { .speed = 8.0 });

  const auto step = run(state, { .drive = 0.0, .yaw_rate = 0.5, .steered = true }, {}, ice, 1.5);

  const double grip = 0.1 * control::standard_gravity;
  CHECK(control::lateral_slip(state, {}) == Approx(0.0).margin(1e-6));
  CHECK(step.imu.yaw_rate == Approx(grip / 8.0).epsilon(1e-3));
  CHECK(step.imu.lateral_acceleration == Approx(grip).epsilon(1e-6));
}

TEST_CASE("A sideways slide is arrested when there is grip to spare", "[contact]")
{
  control::ContactState state{ .position = { 0.0, 0.0, 0.0 }, .velocity = { 2.0, 1.0, 0.0 }, .yaw = 0.0, .wheel_speed = 2.0 };

  run(state, { .drive = 0.0, .yaw_rate = 0.0 }, {}, grippy, 0.5);

  CHECK(control::lateral_slip(state, {}) == Approx(0.0).margin(1e-9));
  CHECK(control::forward_speed(state, {}) == Approx(2.0).epsilon(1e-9));
}

TEST_CASE("Braking hard on ice locks the wheels, leaving little grip to turn with", "[contact]")
{
  auto ice = grippy;
  ice.traction_coefficient = 0.1;
  auto state = control::make_contact_state({}, { .speed = 8.0 });

  const auto step = run(state, { .drive = -5.0, .yaw_rate = 0.3 }, {}, ice, 0.3);

  CHECK(state.wheel_speed == Approx(0.0).margin(1e-9));
  CHECK(std::abs(step.imu.lateral_acceleration) < 0.25 * 0.1 * control::standard_gravity);
}

TEST_CASE("Wheels roll with the ground while they neither drive nor brake", "[contact]")
{
  auto state = control::make_contact_state({}, { .speed = 3.0 });

  run(state, { .drive = 0.0, .yaw_rate = 0.2 }, {}, grippy, 1.0);

  CHECK(state.wheel_speed == Approx(control::forward_speed(state, {})).margin(1e-9));
}

TEST_CASE("Below the grip a driven tyre turns faster than the ground, by a slip that grows faster than the drive near "
          "the grip",
  "[contact]")
{
  auto ice = grippy;
  ice.traction_coefficient = 0.15;
  const double grip = 0.15 * control::standard_gravity;
  auto lightly = control::make_contact_state({}, { .speed = 5.0 });
  auto hard = lightly;

  control::step_contact(lightly, { .drive = 0.25 * grip }, {}, ice, wheels, 20.0, dt);
  control::step_contact(hard, { .drive = 0.9 * grip }, {}, ice, wheels, 20.0, dt);

  const double light_slip = lightly.wheel_speed / control::forward_speed(lightly, {}) - 1.0;
  const double hard_slip = hard.wheel_speed / control::forward_speed(hard, {}) - 1.0;
  CHECK(light_slip > 0.0);
  CHECK(hard_slip > 1.3 * (0.9 / 0.25) * light_slip);// a linear tyre would slip 3.6 times as much
  CHECK_FALSE(hard.wheels_slipping);
}

TEST_CASE("A light drive slips a tyre by the same ratio on any ground: its stiffness, not the grip, sets the slip",
  "[contact]")
{
  auto ice = grippy;
  ice.traction_coefficient = 0.15;
  auto on_dry = control::make_contact_state({}, { .speed = 5.0 });
  auto on_ice = on_dry;

  control::step_contact(on_dry, { .drive = 0.2 }, {}, grippy, wheels, 20.0, dt);
  control::step_contact(on_ice, { .drive = 0.2 }, {}, ice, wheels, 20.0, dt);

  const double dry_slip = on_dry.wheel_speed / control::forward_speed(on_dry, {}) - 1.0;
  const double ice_slip = on_ice.wheel_speed / control::forward_speed(on_ice, {}) - 1.0;
  CHECK(dry_slip > 0.0);
  CHECK(ice_slip == Approx(dry_slip).epsilon(0.1));
}

TEST_CASE("A braking tyre turns slower than the ground", "[contact]")
{
  auto state = control::make_contact_state({}, { .speed = 5.0 });

  control::step_contact(state, { .drive = -2.0 }, {}, grippy, wheels, 20.0, dt);

  CHECK(state.wheel_speed < control::forward_speed(state, {}));
  CHECK_FALSE(state.wheels_slipping);
}

TEST_CASE("Drive beyond the grip spins the wheels up ahead of the ground, driving with less than the peak grip",
  "[contact]")
{
  auto ice = grippy;
  ice.traction_coefficient = 0.1;
  auto state = control::make_contact_state({}, { .speed = 3.0 });

  const auto step = run(state, { .drive = 3.0 }, {}, ice, 1.0);

  const double grip = 0.1 * control::standard_gravity;
  CHECK(state.wheel_speed > control::forward_speed(state, {}) + 1.0);
  CHECK(step.drive >= wheels.sliding_fraction * grip - 1e-9);
  CHECK(step.drive < 0.95 * grip);
}

TEST_CASE("Spinning wheels grip again once the drive eases", "[contact]")
{
  auto ice = grippy;
  ice.traction_coefficient = 0.1;
  auto state = control::make_contact_state({}, { .speed = 3.0 });

  run(state, { .drive = 3.0 }, {}, ice, 0.3);
  run(state, { .drive = 0.0 }, {}, ice, 2.0);

  CHECK(state.wheel_speed == Approx(control::forward_speed(state, {})).margin(1e-9));
}

TEST_CASE("A slick side slope slides the mass downhill; a grippy one holds the contour", "[contact]")
{
  const control::Terrain rising_north{ .grade_north = 0.3 };
  auto slick_body = grippy;
  slick_body.traction_coefficient = 0.1;
  auto slick = control::make_contact_state(rising_north, { .speed = 2.0 });
  auto held = control::make_contact_state(rising_north, { .speed = 2.0 });

  const auto slick_step = run(slick, {}, rising_north, slick_body, 2.0);
  const auto held_step = run(held, {}, rising_north, grippy, 2.0);

  CHECK(slick.position.y() < -0.3);
  CHECK(held.position.y() == Approx(0.0).margin(1e-9));
  CHECK(held_step.imu.lateral_gravity == Approx(-control::standard_gravity * 0.3 / std::sqrt(1.09)));
  CHECK(slick_step.imu.lateral_acceleration < 0.0);
}

TEST_CASE("Tracks creeping a little ahead of the ground keep most of their grip across a side slope", "[contact]")
{
  // Ice across a side slope that takes half the grip, with the tracks 1% ahead of the ground: under half the slip at
  // which a track grips hardest there.
  const control::Terrain rising_north{ .grade_north = 0.05 };
  auto ice = grippy;
  ice.traction_coefficient = 0.1;
  const control::TractionCurve tracks{ .longitudinal_stiffness = 13.5, .cornering_stiffness = 18.0, .sliding_fraction = 0.9 };
  auto state = control::make_contact_state(rising_north, { .speed = 3.0 });

  for (int i = 0; i < 100; ++i) {
    const double ground = control::forward_speed(state, rising_north);
    control::step_contact(state, { .forward_speed = 1.01 * ground, .yaw_rate = 0.0 }, rising_north, ice, tracks, 20.0, dt);
  }

  CHECK(control::lateral_slip(state, rising_north) > -0.1);// drifting downhill (right) at a crawl, not sliding away
}

TEST_CASE("The mass never rolls backwards down a grade it was asked to hold", "[contact]")
{
  const control::Terrain uphill_east{ .grade_east = 0.3 };
  auto state = control::make_contact_state(uphill_east, { .speed = 0.0 });

  const auto step = run(state, { .drive = 0.0 }, uphill_east, grippy, 1.0);

  CHECK(control::forward_speed(state, uphill_east) == Approx(0.0));
  CHECK(state.position.x() == Approx(0.0).margin(1e-12));
  CHECK(step.imu.longitudinal_acceleration == Approx(0.0).margin(1e-12));
}

TEST_CASE("Rolling resistance scales with the normal load", "[contact]")
{
  auto rolling = grippy;
  rolling.rolling_resistance = 0.1;
  rolling.traction_coefficient = 2.0;// enough to hold the 45° grade
  const control::Terrain uphill_east{ .grade_east = 1.0 };// 45°: normal load g/√2
  auto flat = control::make_contact_state({}, { .speed = 3.0 });
  auto steep = control::make_contact_state(uphill_east, { .speed = 3.0 });

  const double gravity_along = control::standard_gravity / std::numbers::sqrt2;
  const auto flat_step = run(flat, { .drive = 0.0 }, {}, rolling, 0.05);
  const auto steep_step = run(steep, { .drive = gravity_along }, uphill_east, rolling, 0.05);

  CHECK(flat_step.net_acceleration == Approx(-0.1 * control::standard_gravity).epsilon(1e-3));
  CHECK(steep_step.net_acceleration == Approx(-0.1 * control::standard_gravity / std::numbers::sqrt2).epsilon(1e-3));
}

TEST_CASE("A track speed target pulls the ground up to it at once, short by the track's slip", "[contact]")
{
  auto state = control::make_contact_state({}, { .speed = 2.0 });

  const auto step = control::step_contact(state, { .forward_speed = 2.05 }, {}, grippy, wheels, 20.0, dt);

  const double ground = control::forward_speed(state, {});
  CHECK(state.wheel_speed == Approx(2.05));
  CHECK(ground < 2.05);
  CHECK(ground > 2.0);
  CHECK(step.drive == Approx((ground - 2.0) / dt));
  CHECK_FALSE(state.wheels_slipping);
}

TEST_CASE("Braking at the edge of the grip never pushes the mass forward", "[contact]")
{
  auto ice = grippy;
  ice.traction_coefficient = 0.1;
  const double grip = 0.1 * control::standard_gravity;
  auto state = control::make_contact_state({}, { .speed = 6.0 });

  double most_forward_drive = -grip;
  for (int i = 0; i < 50; ++i) {
    const auto step = control::step_contact(state, { .drive = -1.02 * grip }, {}, ice, wheels, 20.0, dt);
    most_forward_drive = std::max(most_forward_drive, step.drive);
  }

  CHECK(most_forward_drive <= 0.0);
}

TEST_CASE("A tyre tipping into a slide passes its full grip until its slip passes the peak", "[contact]")
{
  auto ice = grippy;
  ice.traction_coefficient = 0.15;
  const double grip = 0.15 * control::standard_gravity;
  auto state = control::make_contact_state({}, { .speed = 6.0 });
  control::step_contact(state, { .drive = -0.9 * grip }, {}, ice, wheels, 20.0, dt);

  const auto step = control::step_contact(state, { .drive = -1.05 * grip }, {}, ice, wheels, 20.0, dt);

  CHECK(step.drive == Approx(-grip).epsilon(0.01));
}

namespace {
// Moving forward at `speed` while sliding sideways (to the left) at `slide`.
auto sliding_sideways(double speed, double slide) -> control::ContactState
{
  auto state = control::make_contact_state({}, { .speed = speed });
  state.velocity.y() = slide;
  return state;
}
}// namespace

TEST_CASE("Wheels on a body sliding sideways pass the drive asked of them, rolling rather than locking", "[contact]")
{
  auto state = sliding_sideways(5.0, 2.0);

  const auto step = control::step_contact(state, { .drive = -1.0 }, {}, grippy, wheels, 20.0, dt);

  CHECK(step.drive == Approx(-1.0).epsilon(1e-6));
  CHECK_FALSE(state.wheels_slipping);
  CHECK(state.wheel_speed > 4.0);
}

TEST_CASE("Wheels left without drive on a body sliding sideways neither brake nor drive it", "[contact]")
{
  auto state = sliding_sideways(5.0, 2.0);
  state.wheel_speed = 4.8;// a slip left over from braking

  double largest_drive = 0.0;
  for (int i = 0; i < 20; ++i) {
    const auto step = control::step_contact(state, { .drive = 0.0 }, {}, grippy, wheels, 20.0, dt);
    largest_drive = std::max(largest_drive, std::abs(step.drive));
  }

  CHECK(largest_drive < 1e-6);
}
