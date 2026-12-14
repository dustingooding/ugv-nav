#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>

#include "control/grip_estimator.hpp"
#include "control/track_grip.hpp"
#include "control/vehicle_state.hpp"

using Catch::Approx;

namespace {
// Tracks 1.2 m apart with 1.2 m patches, the center of mass 0.45 m above them and 0.1 m left of the middle.
auto layout() -> control::TrackGripLayout
{
  return { .chassis = { .center_of_mass = control::pose_at(0.0, 0.1, 0.45),
             .inertia = Eigen::Vector3d{ 90.0, 146.0, 200.0 }.asDiagonal(),
             .imu = control::pose_at(0.3, 0.0, 0.7) },
    .tracks = { .left = control::pose_at(0.0, 0.6, 0.0),
      .right = control::pose_at(0.0, -0.6, 0.0),
      .contact_length = 1.2 },
    .mass = 400.0,
    .cornering_stiffness = 18.0 };
}

constexpr double dry_grip = 0.9 * control::standard_gravity;
}// namespace

TEST_CASE("Track grip: a pivot scrubs with all the grip at a quarter of the patch length", "[track_grip]")
{
  CHECK(control::scrub_moment(layout(), dry_grip, 1.0, 0.0) == Approx(dry_grip * 1.2 / 4.0));
  CHECK(control::scrub_moment(layout(), dry_grip, -1.0, 0.0) == Approx(-dry_grip * 1.2 / 4.0));
}

TEST_CASE("Track grip: a wide turn scrubs in proportion to its curvature, by the cornering stiffness of the tracks",
  "[track_grip]")
{
  const double curvature = 0.01;
  const double speed = 10.0;
  const double linear = 18.0 * control::standard_gravity * curvature * 1.2 * 1.2 / 16.0;

  CHECK(control::scrub_moment(layout(), dry_grip, curvature * speed, speed) == Approx(linear).epsilon(0.05));
}

TEST_CASE("Track grip: the scrub of a turn depends on its curvature, not its speed", "[track_grip]")
{
  const double curvature = 0.2;

  CHECK(control::scrub_moment(layout(), dry_grip, curvature * 1.0, 1.0)
        == Approx(control::scrub_moment(layout(), dry_grip, curvature * 4.0, 4.0)));
}

TEST_CASE("Track grip: a tight turn on slippery ground scrubs with all of its little grip", "[track_grip]")
{
  const double ice_grip = 0.1 * control::standard_gravity;

  CHECK(control::scrub_moment(layout(), ice_grip, 0.5, 2.0) == Approx(ice_grip * 1.2 / 4.0));
}

TEST_CASE("Track grip: a yaw rate that dithers about zero at rest scrubs little", "[track_grip]")
{
  CHECK(std::abs(control::scrub_moment(layout(), dry_grip, 0.002, 0.0)) < 0.1 * dry_grip * 1.2 / 4.0);
}

TEST_CASE("Track grip: the tracks share the load by the position of the center of mass between them", "[track_grip]")
{
  const auto shares = control::track_shares(layout());

  CHECK(shares.left.load == Approx(0.7 / 1.2));
  CHECK(shares.right.load == Approx(0.5 / 1.2));
}

TEST_CASE("Track grip: a yaw moment adds drive to the right track and takes it from the left track", "[track_grip]")
{
  const auto shares = control::track_shares(layout());

  CHECK(shares.left.moment == Approx(-1.0 / 1.2));
  CHECK(shares.right.moment == Approx(1.0 / 1.2));
}

TEST_CASE("Track grip: each track works against the scrub of the other track, which grips while it slides along",
  "[track_grip]")
{
  const auto shares = control::track_shares(layout());

  CHECK(shares.left.scrub == Approx(0.5 / 1.2));
  CHECK(shares.right.scrub == Approx(0.7 / 1.2));
}

TEST_CASE("Track grip: a side force toward the left moves load to the right track", "[track_grip]")
{
  const auto shares = control::track_shares(layout());
  const double side_force = 2.0;
  const double transfer = 0.45 * side_force / (control::standard_gravity * 1.2);

  CHECK(shares.left.share(side_force) == Approx(0.7 / 1.2 - transfer));
  CHECK(shares.right.share(side_force) == Approx(0.5 / 1.2 + transfer));
}

TEST_CASE("Track grip: a track that a side force lifts carries no share", "[track_grip]")
{
  const auto shares = control::track_shares(layout());

  CHECK(shares.left.share(100.0) == 0.0);
}

TEST_CASE("Track grip: the yaw radius squared is the yaw inertia per unit mass", "[track_grip]")
{
  CHECK(control::yaw_radius_squared(layout()) == Approx(200.0 / 400.0));
}

TEST_CASE("Track grip: straight ahead each track feels the force of the whole vehicle", "[track_grip]")
{
  const auto felt = control::hardest_track_force(layout(), dry_grip, { 2.0, 0.0 }, { .speed = 3.0, .yaw_rate = 0.0 });

  CHECK(felt.x() == Approx(2.0));
  CHECK(felt.y() == Approx(0.0).margin(1e-12));
}

TEST_CASE("Track grip: in a turn the outer track also feels the scrub of the inner track", "[track_grip]")
{
  // A tight turn scrubs with all of the grip at a quarter of the patch length. The outer (right) track carries its
  // share of the drive and works against the scrub of the inner track: the scrub moment × scrub / (w × its share).
  const auto shares = control::track_shares(layout());
  const double scrub = control::scrub_moment(layout(), dry_grip, 1.0, 1.0);

  const auto felt = control::hardest_track_force(layout(), dry_grip, { 2.0, 0.0 }, { .speed = 1.0, .yaw_rate = 1.0 });

  CHECK(felt.x() == Approx(2.0 + shares.right.scrub * scrub / (1.2 * shares.right.load)));
}

TEST_CASE("Track grip: a skid-steer whose outer track drives at its grip through a tight turn on mud shows the grip of "
          "that track",
  "[track_grip]")
{
  // Symmetric tracks 1.2 m apart with 1.2 m patches. Each track works against half of the scrub moment grip·L/4, so
  // the outer track feels the drive plus grip·L/(4·w) = grip/4. It is at its grip when grip = drive / (3/4).
  auto symmetric = layout();
  symmetric.chassis.center_of_mass = control::pose_at(0.0, 0.0, 0.45);
  const double drive = 2.94;

  CHECK(control::grip_at_track_limit(symmetric, { drive, 0.0 }, { .speed = 2.0, .yaw_rate = 0.6 }) == Approx(drive / 0.75).epsilon(1e-3));
}

namespace {
// The layout with its center of mass in the middle: each track carries half of the load.
auto symmetric_layout() -> control::TrackGripLayout
{
  auto symmetric = layout();
  symmetric.chassis.center_of_mass = control::pose_at(0.0, 0.0, 0.45);
  return symmetric;
}
}// namespace

TEST_CASE("Track grip: a yaw acceleration loads each track by the yaw inertia over the track width", "[track_grip]")
{
  // k² = 200/400 = 0.5 m². A yaw acceleration of 1.2 rad/s² needs k²·ṙ/w = 0.5 m/s² from each track, which carries
  // half of the load: 1.0 m/s² of its own grip.
  const auto felt =
    control::hardest_track_force(symmetric_layout(), dry_grip, { 0.0, 0.0 }, { .speed = 3.0, .yaw_rate = 0.0, .yaw_acceleration = 1.2 });

  CHECK(std::abs(felt.x()) == Approx(1.0));
}

TEST_CASE("Track grip: the outer track of a turn that starts feels the drive and the yaw acceleration", "[track_grip]")
{
  const auto felt =
    control::hardest_track_force(symmetric_layout(), dry_grip, { 2.0, 0.0 }, { .speed = 3.0, .yaw_rate = 0.0, .yaw_acceleration = 1.2 });

  CHECK(felt.x() == Approx(3.0));
}

TEST_CASE("Track grip: a yaw reversal at the grip of the tracks shows that grip", "[track_grip]")
{
  CHECK(control::grip_at_track_limit(symmetric_layout(), { 0.0, 0.0 }, { .speed = 3.0, .yaw_rate = 0.0, .yaw_acceleration = -1.2 })
        == Approx(1.0).epsilon(1e-3));
}

namespace {
// The symmetric layout with the center of mass on the ground: each half of each patch carries a quarter of the load.
auto flat_layout() -> control::TrackGripLayout
{
  auto flat = symmetric_layout();
  flat.chassis.center_of_mass = control::pose_at(0.0, 0.0, 0.0);
  return flat;
}
}// namespace

TEST_CASE("Track halves: straight ahead each half feels the drive of the whole vehicle", "[track_grip]")
{
  const auto felt = control::hardest_half_force(flat_layout(), { .drives = { .left = 0.5, .right = 0.5 } });

  CHECK(felt.norm() == Approx(1.0));
}

TEST_CASE("Track halves: the side force shares by load, so each half feels the side force of the whole vehicle",
  "[track_grip]")
{
  // The center of mass 0.45 m up moves load to the outer track, and the side force follows the load.
  const auto felt = control::hardest_half_force(symmetric_layout(), { .lateral = 0.8 });

  CHECK(felt.norm() == Approx(0.8));
}

TEST_CASE("Track halves: in a steady pivot the ends of the patches carry the scrub that balances the track drives",
  "[track_grip]")
{
  // Track drives ±0.5 m/s² at ±0.6 m make a yaw moment of 0.6. The scrub at the ends of the patches (±0.3 m) balances
  // it with 0.5 m/s² sideways at each half. A half carries a quarter of the load: it feels 1.0 along and 2.0 across.
  const auto felt = control::hardest_half_force(flat_layout(), { .drives = { .left = -0.5, .right = 0.5 } });

  CHECK(std::abs(felt.x()) == Approx(1.0));
  CHECK(std::abs(felt.y()) == Approx(2.0));
}

TEST_CASE("Track halves: a track drive difference that yaws the body up leaves no scrub", "[track_grip]")
{
  // The moment 0.6 of the track drives gives k²·ṙ = 0.5 · 1.2 = 0.6, all of it.
  const auto felt = control::hardest_half_force(
    flat_layout(), { .drives = { .left = -0.5, .right = 0.5 }, .yaw_acceleration = 1.2 });

  CHECK(std::abs(felt.x()) == Approx(1.0));
  CHECK(felt.y() == Approx(0.0).margin(1e-9));
}

namespace {
// A wheeled skid-steer: two wheels on each side read as one patch, 0.9 m long and 1.1 m from the other.
auto short_patch_layout() -> control::TrackGripLayout
{
  return { .chassis = { .center_of_mass = control::pose_at(0.0, 0.0, 0.45),
             .inertia = Eigen::Vector3d{ 69.2, 80.0, 112.4 }.asDiagonal(),
             .imu = control::pose_at(0.2, 0.0, 0.85) },
    .tracks = { .left = control::pose_at(0.0, 0.55, 0.0), .right = control::pose_at(0.0, -0.55, 0.0), .contact_length = 0.9 },
    .mass = 320.0,
    .cornering_stiffness = 10.0 };
}

// A gentle cruise at 3.5 m/s with unequal track drives, turning at `yaw_rate`.
auto cruise(double yaw_rate) -> control::TrackForceReading
{
  return { .drives = { .left = 0.37, .right = 0.73 }, .lateral = 3.5 * yaw_rate, .yaw_rate = yaw_rate };
}

auto component_shortfall(const control::HardestHalfForces& forces) -> double
{
  return std::max(std::abs(forces.demanded.x()) - std::abs(forces.delivered.x()),
    std::abs(forces.demanded.y()) - std::abs(forces.delivered.y()));
}
}// namespace

TEST_CASE("Track halves: a demanded motion close to the delivered one feels close to the same force on the same half",
  "[track_grip]")
{
  // The hardest half of each reading on its own can be a different half, split another way, with about the same
  // magnitude. The pair reads both on the half and split of the delivered reading, so a small difference of motion
  // stays below the shortfall that the grip estimator takes for a slide.
  const double slide_shortfall = control::GripEstimatorParams{}.shortfall_threshold;
  for (const double demanded_yaw_rate : { 0.08, 0.091, 0.1 }) {
    const auto forces = control::hardest_half_forces(short_patch_layout(), cruise(demanded_yaw_rate), cruise(0.085));
    CHECK(component_shortfall(forces) < slide_shortfall);
    CHECK(forces.delivered.isApprox(control::hardest_half_force(short_patch_layout(), cruise(0.085))));
  }
}

TEST_CASE("Track halves: a demanded turn that the body does not make shows as a shortfall on the same half",
  "[track_grip]")
{
  const auto forces = control::hardest_half_forces(short_patch_layout(), cruise(0.4), cruise(0.085));

  CHECK(component_shortfall(forces) > 0.5);
}
