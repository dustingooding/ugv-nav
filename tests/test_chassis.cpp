#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <numbers>

#include "control/chassis.hpp"

using Catch::Approx;

namespace {
// Wheelbase 2.5 m, the center of mass 1.0 m ahead of the rear axle and 0.5 m above the ground.
auto test_chassis() -> control::Chassis
{
  return { .center_of_mass = control::pose_at(1.0, 0.0, 0.5),
    .inertia = Eigen::Vector3d{ 400.0, 1'800.0, 2'000.0 }.asDiagonal(),
    .imu = control::pose_at(1.0, 0.0, 0.5) };
}

auto test_axles() -> control::Axles
{
  return { .front = control::pose_at(2.5, 0.0, 0.0), .rear = Eigen::Isometry3d::Identity() };
}

constexpr double g = 9.8;
}// namespace

TEST_CASE("Chassis: the wheelbase is the distance between the axle contacts", "[chassis]")
{
  auto axles = test_axles();
  axles.rear = control::pose_at(-0.2, 0.0, 0.0);

  CHECK(control::wheelbase(axles) == Approx(2.7));
}

TEST_CASE("Chassis: at rest the axle nearer the center of mass carries more of the weight", "[chassis]")
{
  const auto loads = control::axle_loads(test_chassis(), test_axles(), g, 0.0);

  CHECK(loads.front == Approx(0.4 * g));
  CHECK(loads.rear == Approx(0.6 * g));
}

TEST_CASE("Chassis: a forward tire force moves load from the front axle to the rear axle", "[chassis]")
{
  // The force acts 0.5 m below the center of mass: 0.5 · 2.0 / 2.5 = 0.4 moves to the rear.
  const auto loads = control::axle_loads(test_chassis(), test_axles(), g, 2.0);

  CHECK(loads.front == Approx(0.4 * g - 0.4));
  CHECK(loads.rear == Approx(0.6 * g + 0.4));
}

TEST_CASE("Chassis: a braking tire force moves load from the rear axle to the front axle", "[chassis]")
{
  const auto loads = control::axle_loads(test_chassis(), test_axles(), g, -2.0);

  CHECK(loads.front == Approx(0.4 * g + 0.4));
  CHECK(loads.rear == Approx(0.6 * g - 0.4));
}

TEST_CASE("Chassis: a higher center of mass moves more load", "[chassis]")
{
  auto chassis = test_chassis();
  chassis.center_of_mass = control::pose_at(1.0, 0.0, 1.0);

  const auto loads = control::axle_loads(chassis, test_axles(), g, 2.0);

  CHECK(loads.rear == Approx(0.6 * g + 0.8));
}

TEST_CASE("Chassis: an axle that the load transfer would lift carries no load, and the other axle carries all of it",
  "[chassis]")
{
  const auto loads = control::axle_loads(test_chassis(), test_axles(), g, -30.0);

  CHECK(loads.front == Approx(g));
  CHECK(loads.rear == Approx(0.0));
}

TEST_CASE("Chassis: a payload that moves the center of mass forward moves the static load to the front axle",
  "[chassis]")
{
  auto chassis = test_chassis();
  chassis.center_of_mass = control::pose_at(1.5, 0.0, 0.5);

  const auto loads = control::axle_loads(chassis, test_axles(), g, 0.0);

  CHECK(loads.front == Approx(0.6 * g));
}

TEST_CASE("Chassis: the yaw inertia is about the z axis of base_link, whatever the axes of the inertia", "[chassis]")
{
  auto chassis = test_chassis();
  CHECK(control::yaw_inertia(chassis) == Approx(2'000.0));

  // The principal axes turned 90° about x: the inertia axis that was y is now along z.
  chassis.center_of_mass.rotate(Eigen::AngleAxisd{ std::numbers::pi / 2.0, Eigen::Vector3d::UnitX() });
  CHECK(control::yaw_inertia(chassis) == Approx(1'800.0));
}

TEST_CASE("Chassis: by default the center of mass lies between the axles, above the ground", "[chassis]")
{
  const control::Chassis chassis{};
  const control::Axles axles{};
  const Eigen::Vector3d center = chassis.center_of_mass.translation();

  CHECK(center.x() > axles.rear.translation().x());
  CHECK(center.x() < axles.front.translation().x());
  CHECK(center.z() > 0.0);
  CHECK(control::yaw_inertia(chassis) > 0.0);
}

namespace {
// Tracks 1.2 m apart with 1.6 m ground patches, centered on base_link. The center of mass is 0.2 m ahead of
// base_link, 0.1 m to the left of it, and 0.6 m above the ground.
auto tracked_chassis() -> control::Chassis
{
  return { .center_of_mass = control::pose_at(0.2, 0.1, 0.6),
    .inertia = Eigen::Vector3d{ 130.0, 230.0, 300.0 }.asDiagonal(),
    .imu = control::pose_at(0.0, 0.0, 0.6) };
}

auto test_tracks() -> control::Tracks
{
  return { .left = control::pose_at(0.0, 0.6, 0.0), .right = control::pose_at(0.0, -0.6, 0.0), .contact_length = 1.6 };
}

auto total(const control::TrackLoads& loads) -> double
{
  return loads.left.front + loads.left.rear + loads.right.front + loads.right.rear;
}
}// namespace

TEST_CASE("Chassis: the track width is the distance between the tracks", "[chassis][tracks]")
{
  CHECK(control::track_width(test_tracks()) == Approx(1.2));
}

TEST_CASE("Chassis: at rest the track and the half of each track nearer the center of mass carry more of the weight",
  "[chassis][tracks]")
{
  const auto loads = control::track_loads(tracked_chassis(), test_tracks(), g, Eigen::Vector2d::Zero());

  CHECK(total(loads) == Approx(g));
  // The center of mass is 0.1 m left of the middle of the 1.2 m track width.
  CHECK(loads.left.front + loads.left.rear == Approx(g * 0.7 / 1.2));
  // The front and rear contacts of a track are 0.8 m apart, and the center of mass is 0.2 m ahead of their middle.
  CHECK(loads.left.front / (loads.left.front + loads.left.rear) == Approx(0.6 / 0.8));
  CHECK(loads.right.front / (loads.right.front + loads.right.rear) == Approx(0.6 / 0.8));
}

TEST_CASE("Chassis: a ground force to the left, as in a left turn or on a slope that falls to the left, moves load to "
          "the right track",
  "[chassis][tracks]")
{
  const auto still = control::track_loads(tracked_chassis(), test_tracks(), g, Eigen::Vector2d::Zero());
  const auto turning = control::track_loads(tracked_chassis(), test_tracks(), g, Eigen::Vector2d{ 0.0, 2.0 });

  const double moved = 0.6 * 2.0 / 1.2;
  CHECK(turning.left.front + turning.left.rear == Approx(still.left.front + still.left.rear - moved));
  CHECK(turning.right.front + turning.right.rear == Approx(still.right.front + still.right.rear + moved));
  CHECK(total(turning) == Approx(g));
}

TEST_CASE("Chassis: a forward ground force moves load to the rear of each track", "[chassis][tracks]")
{
  const auto still = control::track_loads(tracked_chassis(), test_tracks(), g, Eigen::Vector2d::Zero());
  const auto driving = control::track_loads(tracked_chassis(), test_tracks(), g, Eigen::Vector2d{ 2.0, 0.0 });

  CHECK(driving.left.rear > still.left.rear);
  CHECK(driving.right.rear > still.right.rear);
  CHECK(driving.left.front + driving.right.front == Approx(still.left.front + still.right.front - 0.6 * 2.0 / 0.8));
  CHECK(total(driving) == Approx(g));
}

TEST_CASE("Chassis: a track that the load transfer would lift carries no load", "[chassis][tracks]")
{
  const auto loads = control::track_loads(tracked_chassis(), test_tracks(), g, Eigen::Vector2d{ 0.0, 20.0 });

  CHECK(loads.left.front == Approx(0.0));
  CHECK(loads.left.rear == Approx(0.0));
  CHECK(total(loads) == Approx(g));
}
