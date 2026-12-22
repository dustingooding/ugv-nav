#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <utility>

#include "control/imu_mount.hpp"
#include "control/side_grip.hpp"
#include "shipped_vehicles.hpp"
#include "sim/skid_steer_plant.hpp"

using Catch::Approx;

// The reading of the half-patch forces against the plant. The reading gets what the sensors give: the drive of each
// side, the IMU acceleration and the gyro. The plant gives the fraction of its grip that each half of each patch
// uses.

namespace {
struct SteadyTurn
{
  double plant_fraction{};// the hardest half of the plant
  double read_fraction{};// the hardest half of the reading, over the true grip
};

// The default skid-steer on ground with `traction`, in a steady turn at `yaw_rate` after it reaches `speed`.
auto steady_turn(double traction, double speed, double yaw_rate) -> SteadyTurn
{
  auto params = shipped::warthog().plant;
  params.body.traction_coefficient = traction;
  const auto layout = *shipped::warthog().ground_estimator.side_grip;
  sim::SkidSteerPlant plant{ params, {} };
  constexpr double dt = 0.01;
  const double turn_start = 2.0 * speed;
  for (double t = 0.0; t < turn_start + 8.0; t += dt) {
    plant.step({ .speed = speed, .acceleration = 0.5, .yaw_rate = t > turn_start ? yaw_rate : 0.0 }, dt);
  }
  const auto imu = control::to_base_link(plant.imu(), params.chassis.imu, 0.0);
  const auto felt = control::hardest_half_force(layout,
    { .drives = plant.applied_side_drives(),
      .longitudinal = imu.longitudinal_acceleration,
      .lateral = imu.lateral_acceleration,
      .yaw_rate = imu.yaw_rate });
  return { .plant_fraction = std::max(plant.side_grip_used().left, plant.side_grip_used().right),
    .read_fraction = felt.norm() / (traction * control::standard_gravity) };
}
}// namespace

TEST_CASE("Side grip calibration: below the grip, the reading of the half-patch forces matches the plant",
  "[side_grip][calibration]")
{
  for (const auto& [speed, yaw_rate] : { std::pair{ 2.5, 0.2 }, { 4.0, 0.2 }, { 2.5, 0.4 }, { 4.0, 0.4 }, { 1.0, 0.2 } }) {
    const auto turn = steady_turn(0.9, speed, yaw_rate);
    REQUIRE(turn.plant_fraction < 0.95);
    CHECK(turn.read_fraction == Approx(turn.plant_fraction).margin(0.05));
  }
}

TEST_CASE("Side grip calibration: at the grip on ice, mud and dry ground, the reading shows the grip",
  "[side_grip][calibration]")
{
  // Sides that slide carry the sliding grip (sliding_fraction of the peak). The reading is the least grip that carries
  // the measured forces, so it is between the sliding grip and a little more than the peak.
  const double sliding_fraction = shipped::warthog().plant.traction.sliding_fraction;
  for (const double traction : { 0.135, 0.405, 0.9 }) {
    for (const auto& [speed, yaw_rate] : { std::pair{ 1.0, 0.9 }, { 2.5, 0.9 }, { 2.5, 0.45 } }) {
      const auto turn = steady_turn(traction, speed, yaw_rate);
      if (turn.plant_fraction < 0.99) { continue; }
      CHECK(turn.read_fraction > sliding_fraction);
      CHECK(turn.read_fraction < 1.1);
    }
  }
}
