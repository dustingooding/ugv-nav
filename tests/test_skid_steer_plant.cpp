#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>

#include "control/imu_mount.hpp"
#include "control/skid_steer_plant.hpp"

using Catch::Approx;

namespace {
auto ideal_params() -> control::SkidSteerPlantParams
{
  // Tracks 1 m apart with 1 m ground patches, on dry ground. A track turns the body only when the ends of its patch
  // slide, so a track that cannot slide (very high μ) cannot turn it.
  return control::SkidSteerPlantParams{
    .limits = { .max_track_speed = 3.0, .max_yaw_rate = 2.0 },
    .track_width_multiplier = 1.0,
    .track_time_constant = 0.0,
    .max_track_acceleration = 100.0,
    .longitudinal = control::LongitudinalLimits{ .max_acceleration = 2.0, .max_deceleration = 4.0, .max_speed = 3.0 },
    .body = control::VehicleBody{ .mass = 600.0,
      .rolling_resistance = 0.0,
      .drag_area = 0.0,
      .traction_coefficient = 0.9,
      .max_drive_power = 1e9 },
    .tracks = { .left = control::pose_at(0.0, 0.5, 0.0),
      .right = control::pose_at(0.0, -0.5, 0.0),
      .contact_length = 1.0 },
  };
}

// The IMU reading in base_link, in a steady state (no yaw acceleration).
auto steady_imu(const control::SkidSteerPlant& vehicle) -> control::ImuReading
{
  return control::to_base_link(vehicle.imu(), vehicle.params().chassis.imu, 0.0);
}

// The yaw rate that the track speeds ask for.
auto track_yaw_rate(const control::SkidSteerPlant& vehicle) -> double
{
  return (vehicle.right_track_speed() - vehicle.left_track_speed()) / control::track_width(vehicle.params().tracks);
}

void run(control::SkidSteerPlant& plant, const control::TrackDriveCommand& command, double seconds)
{
  for (int i = 0; i < static_cast<int>(seconds / 0.01); ++i) { plant.step(command, 0.01); }
}
static_assert(control::VehiclePlant<control::SkidSteerPlant, control::TrackDriveCommand>);
}// namespace

TEST_CASE("Skid-steer plant: a yaw command at rest pivots it in place with opposite track speeds, slower than the "
          "tracks ask, as the ends of the track patches scrub sideways",
  "[skid_steer_plant]")
{
  control::SkidSteerPlant plant{ ideal_params(), { .x = 2.0, .y = 3.0, .yaw = 0.0, .speed = 0.0 } };

  run(plant, { .yaw_rate = 1.0 }, 1.0);

  CHECK(plant.left_track_speed() == Approx(-0.5));
  CHECK(plant.right_track_speed() == Approx(0.5));
  // The tracks slip along their length until their drive balances the scrub of the patch ends: about 3/4 of the
  // track yaw rate when the patches are as long as the tracks are apart.
  CHECK(plant.state().yaw > 0.6);
  CHECK(plant.state().yaw < 0.9);
  CHECK(plant.state().x == Approx(2.0).margin(0.01));
  CHECK(plant.state().y == Approx(3.0).margin(0.01));
}

TEST_CASE("Skid-steer plant: track speeds saturate at the track speed limit", "[skid_steer_plant]")
{
  const auto params = ideal_params();
  control::SkidSteerPlant plant{ params, { .speed = 3.0 } };

  run(plant, { .speed = 3.0, .yaw_rate = 2.0 }, 2.0);

  CHECK(std::abs(plant.left_track_speed()) <= Approx(params.limits.max_track_speed));
  CHECK(std::abs(plant.right_track_speed()) <= Approx(params.limits.max_track_speed));
}

TEST_CASE("Skid-steer plant: with its drive calibrated for the scrub, it pivots at about the commanded yaw rate on firm "
          "ground",
  "[skid_steer_plant]")
{
  auto params = control::SkidSteerPlantParams{};
  params.body.traction_coefficient = 0.9;
  control::SkidSteerPlant plant{ params, {} };

  run(plant, { .yaw_rate = 0.5 }, 2.0);

  CHECK(plant.actuators().turn == Approx(0.5));
  CHECK(steady_imu(plant).yaw_rate == Approx(0.5).epsilon(0.05));
}

TEST_CASE("Skid-steer plant: in a turn on the move it yaws slower than its tracks ask", "[skid_steer_plant]")
{
  control::SkidSteerPlant plant{ ideal_params(), { .speed = 1.0 } };

  run(plant, { .speed = 1.0, .yaw_rate = 1.0 }, 1.0);

  CHECK(plant.actuators().turn == Approx(track_yaw_rate(plant)));
  CHECK(steady_imu(plant).yaw_rate < 0.95 * track_yaw_rate(plant));
  CHECK(steady_imu(plant).yaw_rate > 0.6 * track_yaw_rate(plant));
}

TEST_CASE("Skid-steer plant: with its left track on ice, it accelerates only as hard as its right track can push, and "
          "the right track turns it toward the ice",
  "[skid_steer_plant][split_grip]")
{
  // A strip of ice under the left track along the x axis. The right track alone grips 0.3 · g / 2 ≈ 1.5 m/s², less than
  // the 2 m/s² that the drive asks for.
  control::SurfaceField ice_strip{ .grip = 1.0 / 3.0, .drag = 1.0, .patches = {} };
  for (int i = 0; i <= 40; ++i) {
    ice_strip.patches.push_back({ .x = 0.25 * i - 1.0, .y = 0.5, .radius = 0.3, .grip = 0.01 });
  }
  control::SkidSteerPlant plant{ ideal_params(), {}, {}, ice_strip };

  run(plant, { .speed = 3.0, .acceleration = 2.0 }, 1.0);

  CHECK(plant.state().speed < 1.6);
  CHECK(plant.state().speed > 0.8);
  CHECK(plant.state().yaw > 0.01);
}

TEST_CASE("Skid-steer plant: across a slope its downhill track carries more of the load", "[skid_steer_plant][terrain]")
{
  // Heading east across a slope that rises to the north: the right track is downhill.
  const control::Terrain side_slope{ .grade_north = 0.3 };
  control::SkidSteerPlant plant{ ideal_params(), { .x = 0, .y = 0, .yaw = 0.0, .speed = 1.0 }, side_slope };

  run(plant, { .speed = 1.0 }, 0.5);

  const auto loads = plant.track_loads();
  CHECK(loads.right.front + loads.right.rear > 1.2 * (loads.left.front + loads.left.rear));
}

TEST_CASE(
  "Skid-steer plant: tracks lag the command and respect the track "
  "acceleration limit",
  "[skid_steer_plant]")
{
  auto params = ideal_params();
  params.track_time_constant = 0.3;
  params.max_track_acceleration = 1.0;
  control::SkidSteerPlant plant{ params, {} };

  run(plant, { .speed = 3.0, .acceleration = 2.0 }, 0.5);

  CHECK(plant.state().speed <= Approx(0.5));
  CHECK(plant.state().speed > 0.1);
}

TEST_CASE("Skid-steer plant: a command to stop at rest does not drive the vehicle backwards", "[skid_steer_plant]")
{
  control::SkidSteerPlant plant{ ideal_params(), {} };

  run(plant, { .speed = 0.0, .acceleration = 3.0 }, 1.0);

  CHECK(plant.state().speed == Approx(0.0).margin(1e-9));
}

TEST_CASE("Skid-steer plant: its tracks hold their speed uphill while their motors can", "[skid_steer_plant][terrain]")
{
  control::SkidSteerPlant plant{ ideal_params(), { .x = 0, .y = 0, .yaw = 0.0, .speed = 2.0 }, { .grade_east = 0.1 } };

  run(plant, { .speed = 2.0 }, 1.0);

  CHECK(plant.state().speed == Approx(2.0).margin(0.05));
}

TEST_CASE("Skid-steer plant: on a climb past the power of its motors, its tracks slow with the vehicle below the "
          "commanded speed",
  "[skid_steer_plant][terrain][motor]")
{
  // Up a 50% grade, gravity and rolling resistance take about 4.9 m/s². The 8 kW of the motors give that up to about
  // 2.7 m/s.
  const control::SkidSteerPlantParams params{};
  control::SkidSteerPlant plant{ params, { .x = 0, .y = 0, .yaw = 0.0, .speed = 3.5 }, { .grade_east = 0.5 } };

  run(plant, { .speed = 3.5 }, 5.0);

  CHECK(plant.state().speed < 3.0);
  CHECK(plant.state().speed > 2.4);
  CHECK(plant.wheel_speed() < 3.0);
}

TEST_CASE("Skid-steer plant: its track motors share the drive power, so one track can climb with all of it",
  "[skid_steer_plant][terrain][motor]")
{
  // A strip of ice under the left track. Up a 30% grade, gravity and rolling resistance take about 3.4 m/s², which the
  // right track alone pushes. At 3 m/s that is about 6 kW, more than half of the 8 kW.
  control::SurfaceField ice_strip{ .grip = 1.0, .drag = 1.0, .patches = {} };
  for (int i = 0; i <= 80; ++i) {
    ice_strip.patches.push_back({ .x = 0.25 * i - 1.0, .y = 0.5, .radius = 0.3, .grip = 0.01 });
  }
  const control::SkidSteerPlantParams params{};
  control::SkidSteerPlant plant{ params, { .x = 0, .y = 0, .yaw = 0.0, .speed = 3.0 }, { .grade_east = 0.3 }, ice_strip };

  run(plant, { .speed = 3.0 }, 2.0);

  CHECK(plant.state().speed > 2.8);
}

TEST_CASE("Skid-steer plant: a speed command on ice spins its tracks at the commanded speed, with no limit on the slip",
  "[skid_steer_plant][wheel_speed][motor]")
{
  const control::SkidSteerPlantParams params{};
  const control::SurfaceField ice{ .grip = 0.12, .drag = 1.0, .patches = {} };
  control::SkidSteerPlant plant{ params, {}, {}, ice };

  run(plant, { .speed = 3.0 }, 2.0);

  CHECK(plant.wheel_speed() == Approx(3.0).margin(0.01));
  CHECK(plant.state().speed < 2.0);
}

TEST_CASE("Skid-steer plant: its speed setpoint moves to the commanded speed at the commanded rate",
  "[skid_steer_plant]")
{
  control::SkidSteerPlant plant{ ideal_params(), {} };

  run(plant, { .speed = 2.0, .acceleration = 1.0 }, 1.0);

  CHECK(plant.wheel_speed() == Approx(1.0).margin(0.02));
}

TEST_CASE(
  "Skid-steer plant: a slope steeper than traction allows cannot be "
  "climbed and the vehicle does not roll back",
  "[skid_steer_plant][terrain]")
{
  auto params = ideal_params();
  params.body.traction_coefficient = 0.4;
  control::SkidSteerPlant plant{
    params, { .x = 0, .y = 0, .yaw = std::numbers::pi / 2.0, .speed = 0.0 }, { .grade_north = 0.6 }
  };

  run(plant, { .speed = 3.0, .acceleration = params.longitudinal.max_acceleration }, 3.0);

  CHECK(plant.state().speed == Approx(0.0).margin(1e-9));
  CHECK(plant.state().y == Approx(0.0).margin(1e-4));
}

TEST_CASE("Skid-steer plant: pivoting in place works on a slope", "[skid_steer_plant][terrain]")
{
  control::SkidSteerPlant plant{ ideal_params(), { .x = 0, .y = 0, .yaw = 0.0, .speed = 0.0 }, { .grade_east = 0.1 } };

  run(plant, { .yaw_rate = 1.0 }, 1.0);

  // As on flat ground, the patch ends scrub (see the pivot test above).
  CHECK(plant.state().yaw > 0.6);
  CHECK(plant.state().yaw < 0.9);
  CHECK(std::hypot(plant.state().x, plant.state().y) < 0.05);
}

TEST_CASE(
  "Skid-steer plant: a slick side slope makes it slide downhill off "
  "its heading",
  "[skid_steer_plant][slip]")
{
  auto params = ideal_params();
  params.body.traction_coefficient = 0.15;// slick
  const control::Terrain side_slope{ .grade_north = 0.3 };// gravity pulls south
  control::SkidSteerPlant plant{ params, { .x = 0, .y = 0, .yaw = 0.0, .speed = 2.0 }, side_slope };

  run(plant, { .speed = 2.0 }, 3.0);

  CHECK(plant.state().y < -0.3);// drifted downhill (south)
  CHECK(plant.lateral_slip() < 0.0);
}

TEST_CASE("Skid-steer plant: on a grippy side slope it moves down the slope only at the small slip angle of its tracks",
  "[skid_steer_plant][slip]")
{
  const control::Terrain side_slope{ .grade_north = 0.3 };
  control::SkidSteerPlant plant{ ideal_params(), { .x = 0, .y = 0, .yaw = 0.0, .speed = 2.0 }, side_slope };

  run(plant, { .speed = 2.0 }, 3.0);

  CHECK(plant.state().y < 0.0);
  CHECK(plant.state().y > -0.03 * plant.state().x);
}

TEST_CASE("Skid-steer plant: parked on a side slope it stays put", "[skid_steer_plant][slip]")
{
  const control::Terrain side_slope{ .grade_north = 0.3 };
  control::SkidSteerPlant plant{ ideal_params(), { .x = 0, .y = 0, .yaw = 0.0, .speed = 0.0 }, side_slope };

  run(plant, {}, 3.0);

  CHECK(plant.state().x == Approx(0.0).margin(1e-9));
  CHECK(plant.state().y == Approx(0.0).margin(1e-9));
}

TEST_CASE("Skid-steer plant: its IMU reads the cornering and drive acceleration when the tracks grip",
  "[skid_steer_plant][imu]")
{
  control::SkidSteerPlant plant{ ideal_params(), { .x = 0, .y = 0, .yaw = 0.0, .speed = 2.0 } };

  run(plant, { .speed = 3.0, .acceleration = 0.5, .yaw_rate = 0.5 }, 1.0);

  CHECK(steady_imu(plant).lateral_acceleration
        == Approx(plant.state().speed * steady_imu(plant).yaw_rate).epsilon(0.02));
  CHECK(steady_imu(plant).longitudinal_acceleration == Approx(0.5).epsilon(0.02));
}

TEST_CASE("Skid-steer plant: on a grippy side slope its IMU reads no sideways acceleration",
  "[skid_steer_plant][imu]")
{
  const control::Terrain side_slope{ .grade_north = 0.3 };
  control::SkidSteerPlant plant{ ideal_params(), { .x = 0, .y = 0, .yaw = 0.0, .speed = 2.0 }, side_slope };

  run(plant, { .speed = 2.0 }, 3.0);

  CHECK(steady_imu(plant).lateral_acceleration == Approx(0.0).margin(1e-9));
}

TEST_CASE("Skid-steer plant: its IMU reads the side slope's pull of gravity from its attitude", "[skid_steer_plant][imu]")
{
  // Heading east across a slope that rises to the north. Gravity pulls to the right (south).
  const control::Terrain side_slope{ .grade_north = 0.3 };
  control::SkidSteerPlant plant{ ideal_params(), { .x = 0, .y = 0, .yaw = 0.0, .speed = 2.0 }, side_slope };

  run(plant, { .speed = 2.0 }, 0.1);

  CHECK(plant.imu().lateral_gravity == Approx(-control::standard_gravity * 0.3 / std::sqrt(1.09)).epsilon(0.01));
}

TEST_CASE("Skid-steer plant: its track encoders read a little ahead of the ground while the tracks grip",
  "[skid_steer_plant][wheel_speed]")
{
  const control::SkidSteerPlantParams params{};
  control::SkidSteerPlant vehicle{ params, { .x = 0, .y = 0, .yaw = 0.0, .speed = 1.0 } };

  for (int i = 0; i < 200; ++i) { vehicle.step({ .speed = 4.0, .acceleration = 1.0, .yaw_rate = 0.2 }, 0.01); }

  CHECK(vehicle.wheel_speed() > vehicle.state().speed);
  CHECK(vehicle.wheel_speed() < 1.02 * vehicle.state().speed);
}

TEST_CASE("Skid-steer plant: full drive on ice runs the tracks faster than the ground", "[skid_steer_plant][wheel_speed]")
{
  const control::SkidSteerPlantParams params{};
  const control::SurfaceField ice{ .grip = 0.12, .drag = 1.0, .patches = {} };
  control::SkidSteerPlant vehicle{ params, { .x = 0, .y = 0, .yaw = 0.0, .speed = 1.0 }, {}, ice };

  for (int i = 0; i < 100; ++i) { vehicle.step({ .speed = 4.0, .acceleration = params.longitudinal.max_acceleration }, 0.01); }

  CHECK(vehicle.wheel_speed() > vehicle.state().speed + 0.1);
}

TEST_CASE("Skid-steer plant: its drive sensor reads the drive the tracks pass", "[skid_steer_plant][drive]")
{
  const control::SkidSteerPlantParams params{};
  control::SkidSteerPlant vehicle{ params, { .x = 0, .y = 0, .yaw = 0.0, .speed = 1.0 } };

  for (int i = 0; i < 100; ++i) { vehicle.step({ .speed = 4.0, .acceleration = 1.0 }, 0.01); }

  const double road_load = control::road_load(params.body, vehicle.state().speed, 0.0);
  CHECK(vehicle.applied_drive() == Approx(vehicle.net_acceleration() + road_load).margin(0.02));
  CHECK(vehicle.applied_drive() > 0.5);
}

TEST_CASE("Skid-steer plant: a track that drives straight ahead uses the fraction of its grip that the drive needs",
  "[skid_steer_plant][track_grip]")
{
  // The center of mass on the ground: no load transfer, so each half of each patch carries a quarter of the load.
  auto params = ideal_params();
  params.chassis.center_of_mass = control::pose_at(0.0, 0.0, 0.0);
  control::SkidSteerPlant plant{ params, { .x = 0.0, .y = 0.0, .yaw = 0.0, .speed = 0.0 } };

  run(plant, { .speed = 3.0, .acceleration = 1.0 }, 1.0);

  const double needed = 1.0 / (0.9 * control::standard_gravity);
  CHECK(plant.track_grip_used().left == Approx(needed).epsilon(0.05));
  CHECK(plant.track_grip_used().right == Approx(needed).epsilon(0.05));
}

TEST_CASE("Skid-steer plant: a track that slides uses all of its grip", "[skid_steer_plant][track_grip]")
{
  auto params = ideal_params();
  params.body.traction_coefficient = 0.05;
  control::SkidSteerPlant plant{ params, { .x = 0.0, .y = 0.0, .yaw = 0.0, .speed = 0.0 } };

  run(plant, { .speed = 3.0 }, 0.5);

  CHECK(plant.track_grip_used().left == Approx(1.0).epsilon(0.02));
  CHECK(plant.track_grip_used().right == Approx(1.0).epsilon(0.02));
}

TEST_CASE("Skid-steer plant: the motor of each track reads the drive of its track, and the two add up to the drive",
  "[skid_steer_plant]")
{
  control::SkidSteerPlant plant{ ideal_params(), { .x = 0.0, .y = 0.0, .yaw = 0.0, .speed = 0.0 } };

  run(plant, { .speed = 1.5, .acceleration = 1.0, .yaw_rate = 0.5 }, 3.0);

  const auto drives = plant.applied_track_drives();
  CHECK(drives.left + drives.right == Approx(plant.applied_drive()));
  // The outer (right) track drives against the scrub of the turn, and the inner track brakes against it.
  CHECK(drives.right > drives.left + 0.5);
}
