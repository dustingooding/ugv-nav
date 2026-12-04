#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>

#include "control/skid_steer_plant.hpp"

using Catch::Approx;

namespace {
auto ideal_params() -> control::SkidSteerPlantParams
{
  return control::SkidSteerPlantParams{
    .geometry = control::SkidSteerModel{ .track_width = 1.0, .max_track_speed = 3.0, .max_yaw_rate = 2.0 },
    .track_time_constant = 0.0,
    .max_track_acceleration = 100.0,
    .turn_efficiency = 1.0,
    .longitudinal = control::LongitudinalLimits{ .max_acceleration = 2.0, .max_deceleration = 4.0, .max_speed = 3.0 },
    .body = control::VehicleBody{ .mass = 600.0,
      .rolling_resistance = 0.0,
      .drag_area = 0.0,
      .traction_coefficient = 10.0,
      .max_drive_power = 1e9 }
  };
}

void run(control::SkidSteerPlant& plant, const control::ControlInput& command, double seconds)
{
  for (int i = 0; i < static_cast<int>(seconds / 0.01); ++i) { plant.step(command, 0.01); }
}
static_assert(control::VehiclePlant<control::SkidSteerPlant>);
}// namespace

TEST_CASE(
  "Skid-steer plant: a yaw command at rest pivots in place with "
  "opposite track speeds",
  "[skid_steer_plant]")
{
  control::SkidSteerPlant plant{ ideal_params(), { .x = 2.0, .y = 3.0, .yaw = 0.0, .speed = 0.0 } };

  run(plant, { .acceleration = 0.0, .turn = 1.0 }, 1.0);

  CHECK(plant.left_track_speed() == Approx(-0.5));
  CHECK(plant.right_track_speed() == Approx(0.5));
  CHECK(plant.state().yaw == Approx(1.0).margin(0.02));
  CHECK(plant.state().x == Approx(2.0).margin(1e-6));
  CHECK(plant.state().y == Approx(3.0).margin(1e-6));
}

TEST_CASE("Skid-steer plant: track speeds saturate at the track speed limit", "[skid_steer_plant]")
{
  const auto params = ideal_params();
  control::SkidSteerPlant plant{ params, { .speed = 3.0 } };

  run(plant, { .acceleration = 2.0, .turn = 2.0 }, 2.0);

  CHECK(std::abs(plant.left_track_speed()) <= Approx(params.geometry.max_track_speed));
  CHECK(std::abs(plant.right_track_speed()) <= Approx(params.geometry.max_track_speed));
}

TEST_CASE("Skid-steer plant: track slip reduces the achieved yaw rate", "[skid_steer_plant]")
{
  auto params = ideal_params();
  params.turn_efficiency = 0.8;
  control::SkidSteerPlant plant{ params, { .speed = 1.0 } };

  run(plant, { .acceleration = 0.0, .turn = 1.0 }, 1.0);

  CHECK(plant.actuators().turn == Approx(0.8).margin(1e-3));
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

  run(plant, { .acceleration = 2.0, .turn = 0.0 }, 0.5);

  CHECK(plant.state().speed <= Approx(0.5));
  CHECK(plant.state().speed > 0.1);
}

TEST_CASE("Skid-steer plant: braking at rest does not drive the vehicle backwards", "[skid_steer_plant]")
{
  control::SkidSteerPlant plant{ ideal_params(), {} };

  run(plant, { .acceleration = -3.0, .turn = 0.0 }, 1.0);

  CHECK(plant.state().speed == Approx(0.0).margin(1e-9));
}

TEST_CASE(
  "Skid-steer plant: coasting uphill loses speed while the drive holds "
  "no setpoint",
  "[skid_steer_plant][terrain]")
{
  control::SkidSteerPlant plant{ ideal_params(), { .x = 0, .y = 0, .yaw = 0.0, .speed = 2.0 }, { .grade_east = 0.1 } };

  run(plant, {}, 1.0);

  const double gravity_along_slope = control::standard_gravity * std::sin(std::atan(0.1));
  CHECK(plant.state().speed == Approx(2.0 - gravity_along_slope).margin(0.1));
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

  run(plant, { .acceleration = params.longitudinal.max_acceleration, .turn = 0.0 }, 3.0);

  CHECK(plant.state().speed == Approx(0.0).margin(1e-9));
  CHECK(plant.state().y == Approx(0.0).margin(1e-9));
}

TEST_CASE("Skid-steer plant: pivoting in place works on a slope", "[skid_steer_plant][terrain]")
{
  control::SkidSteerPlant plant{ ideal_params(), { .x = 0, .y = 0, .yaw = 0.0, .speed = 0.0 }, { .grade_east = 0.1 } };

  run(plant, { .acceleration = 0.0, .turn = 1.0 }, 1.0);

  CHECK(plant.state().yaw == Approx(1.0).margin(0.05));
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

  run(plant, { .acceleration = 0.0, .turn = 0.0 }, 3.0);

  CHECK(plant.state().y < -0.3);// drifted downhill (south)
  CHECK(plant.lateral_slip() < 0.0);
}

TEST_CASE("Skid-steer plant: a grippy side slope holds the contour", "[skid_steer_plant][slip]")
{
  const control::Terrain side_slope{ .grade_north = 0.3 };
  control::SkidSteerPlant plant{ ideal_params(), { .x = 0, .y = 0, .yaw = 0.0, .speed = 2.0 }, side_slope };

  run(plant, { .acceleration = 0.0, .turn = 0.0 }, 3.0);

  CHECK(plant.state().y == Approx(0.0).margin(1e-6));
}

TEST_CASE("Skid-steer plant: its IMU reads the cornering and drive acceleration when the tracks grip",
  "[skid_steer_plant][imu]")
{
  control::SkidSteerPlant plant{ ideal_params(), { .x = 0, .y = 0, .yaw = 0.0, .speed = 2.0 } };

  run(plant, { .acceleration = 0.5, .turn = 0.5 }, 1.0);

  CHECK(plant.imu().yaw_rate == Approx(plant.actuators().turn));
  CHECK(plant.imu().lateral_acceleration == Approx(plant.state().speed * plant.imu().yaw_rate).epsilon(0.02));
  CHECK(plant.imu().longitudinal_acceleration == Approx(0.5).epsilon(0.02));
}

TEST_CASE("Skid-steer plant: on a grippy side slope its IMU reads no sideways acceleration",
  "[skid_steer_plant][imu]")
{
  const control::Terrain side_slope{ .grade_north = 0.3 };
  control::SkidSteerPlant plant{ ideal_params(), { .x = 0, .y = 0, .yaw = 0.0, .speed = 2.0 }, side_slope };

  run(plant, { .acceleration = 0.0, .turn = 0.0 }, 3.0);

  CHECK(plant.imu().lateral_acceleration == Approx(0.0).margin(1e-9));
}

TEST_CASE("Skid-steer plant: its IMU reads the side slope's pull of gravity from its attitude", "[skid_steer_plant][imu]")
{
  // Heading east across a slope that rises to the north. Gravity pulls to the right (south).
  const control::Terrain side_slope{ .grade_north = 0.3 };
  control::SkidSteerPlant plant{ ideal_params(), { .x = 0, .y = 0, .yaw = 0.0, .speed = 2.0 }, side_slope };

  run(plant, { .acceleration = 0.0, .turn = 0.0 }, 0.1);

  CHECK(plant.imu().lateral_gravity == Approx(-control::standard_gravity * 0.3 / std::sqrt(1.09)).epsilon(0.01));
}

TEST_CASE("Skid-steer plant: its track encoders read a little ahead of the ground while the tracks grip",
  "[skid_steer_plant][wheel_speed]")
{
  const control::SkidSteerPlantParams params{};
  control::SkidSteerPlant vehicle{ params, { .x = 0, .y = 0, .yaw = 0.0, .speed = 1.0 } };

  for (int i = 0; i < 200; ++i) { vehicle.step({ .acceleration = 1.0, .turn = 0.2 }, 0.01); }

  CHECK(vehicle.wheel_speed() > vehicle.state().speed);
  CHECK(vehicle.wheel_speed() < 1.02 * vehicle.state().speed);
}

TEST_CASE("Skid-steer plant: full drive on ice runs the tracks faster than the ground", "[skid_steer_plant][wheel_speed]")
{
  const control::SkidSteerPlantParams params{};
  const control::SurfaceField ice{ .grip = 0.12, .drag = 1.0, .patches = {} };
  control::SkidSteerPlant vehicle{ params, { .x = 0, .y = 0, .yaw = 0.0, .speed = 1.0 }, {}, ice };

  for (int i = 0; i < 100; ++i) { vehicle.step({ .acceleration = params.longitudinal.max_acceleration, .turn = 0.0 }, 0.01); }

  CHECK(vehicle.wheel_speed() > vehicle.state().speed + 0.1);
}

TEST_CASE("Skid-steer plant: its drive sensor reads the drive the tracks pass", "[skid_steer_plant][drive]")
{
  const control::SkidSteerPlantParams params{};
  control::SkidSteerPlant vehicle{ params, { .x = 0, .y = 0, .yaw = 0.0, .speed = 1.0 } };

  for (int i = 0; i < 100; ++i) { vehicle.step({ .acceleration = 1.0, .turn = 0.0 }, 0.01); }

  const double road_load = control::road_load(params.body, vehicle.state().speed, 0.0);
  CHECK(vehicle.applied_drive() == Approx(vehicle.net_acceleration() + road_load).margin(0.02));
  CHECK(vehicle.applied_drive() > 0.5);
}
