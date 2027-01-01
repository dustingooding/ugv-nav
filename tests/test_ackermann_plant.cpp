#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>

#include "control/imu_mount.hpp"
#include "shipped_vehicles.hpp"
#include "sim/ackermann_plant.hpp"

using Catch::Approx;

namespace {
auto default_params() -> sim::AckermannPlantParams
{
  return sim::AckermannPlantParams{ .steering = sim::SteeringLimits{},
    .steering_time_constant = 0.1,
    .acceleration_time_constant = 0.2,
    .longitudinal = control::LongitudinalLimits{} };
}

auto stationary_vehicle(const sim::AckermannPlantParams& params) -> sim::AckermannPlant
{
  return sim::AckermannPlant{ params, { .x = 0.0, .y = 0.0, .yaw = 0.0, .speed = 0.0 } };
}
static_assert(sim::VehiclePlant<sim::AckermannPlant>);

// The IMU reading of the vehicle, taken to base_link with the mount pose. In a steady state the yaw acceleration is
// zero.
auto steady_imu(const sim::AckermannPlant& vehicle) -> control::ImuReading
{
  return control::to_base_link(vehicle.imu(), vehicle.params().chassis.imu, 0.0);
}

auto mount_at(double x, double y, double z, double yaw) -> Eigen::Isometry3d
{
  Eigen::Isometry3d mount = control::pose_at(x, y, z);
  mount.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  return mount;
}
}// namespace

TEST_CASE(
  "Ackermann plant: steering beyond the limit is rate limited and "
  "settles at the angle limit",
  "[ackermann_plant]")
{
  const auto params = default_params();
  auto vehicle = stationary_vehicle(params);

  double max_observed_rate = 0.0;
  double previous = vehicle.actuators().turn;
  for (int i = 0; i < 300; ++i) {
    vehicle.step({ .acceleration = 0.0, .turn = 5.0 }, 0.01);
    const double current = vehicle.actuators().turn;
    max_observed_rate = std::max(max_observed_rate, std::abs(current - previous) / 0.01);
    previous = current;
  }

  CHECK(max_observed_rate <= Approx(params.steering.max_steering_rate));
  CHECK(vehicle.actuators().turn == Approx(params.steering.max_steering_angle));
}

TEST_CASE("Ackermann plant: braking at rest does not roll the vehicle backwards", "[ackermann_plant]")
{
  auto vehicle = stationary_vehicle(default_params());
  for (int i = 0; i < 100; ++i) { vehicle.step({ .acceleration = -3.0, .turn = 0.0 }, 0.01); }

  CHECK(vehicle.state().speed == Approx(0.0));
}

TEST_CASE("Ackermann plant: a vehicle braked to rest with its wheels steered holds a steady brake force",
  "[ackermann_plant]")
{
  constexpr double dt = 0.0025;// [s] the physics step of the simulation
  constexpr double steer = 0.06;// [rad]
  constexpr double full_brakes = -7.0;// [m/s²]
  auto vehicle = sim::AckermannPlant{ shipped::f150().plant, { .x = 0.0, .y = 0.0, .yaw = 0.0, .speed = 5.0 } };
  for (int i = 0; i < 2000; ++i) { vehicle.step({ .acceleration = full_brakes, .turn = steer }, dt); }
  REQUIRE(vehicle.state().speed == Approx(0.0));

  double lowest = vehicle.actuators().acceleration;
  double highest = lowest;
  for (int i = 0; i < 800; ++i) {
    vehicle.step({ .acceleration = full_brakes, .turn = steer }, dt);
    lowest = std::min(lowest, vehicle.actuators().acceleration);
    highest = std::max(highest, vehicle.actuators().acceleration);
  }

  CHECK(highest - lowest < 0.05);
}

TEST_CASE("Ackermann plant: brakes applied at rest hold the vehicle on a descent that they can hold",
  "[ackermann_plant]")
{
  // Down a 15% grade gravity pulls with about 1.5 m/s². Brakes of 3 m/s² hold the vehicle where it stands.
  auto vehicle = stationary_vehicle(default_params());
  vehicle.set_terrain(control::Terrain{ .grade_east = -0.15 });
  for (int i = 0; i < 100; ++i) { vehicle.step({ .acceleration = -3.0, .turn = 0.0 }, 0.01); }
  const double held_at = vehicle.state().x;

  for (int i = 0; i < 500; ++i) { vehicle.step({ .acceleration = -3.0, .turn = 0.0 }, 0.01); }

  CHECK(vehicle.state().x - held_at < 0.005);
  CHECK(vehicle.state().speed < 0.01);
}

TEST_CASE(
  "Ackermann plant: excessive acceleration is limited and speed "
  "saturates at top speed",
  "[ackermann_plant]")
{
  const auto params = default_params();
  auto vehicle = stationary_vehicle(params);
  for (int i = 0; i < 3000; ++i) { vehicle.step({ .acceleration = 50.0, .turn = 0.0 }, 0.01); }

  CHECK(vehicle.actuators().acceleration <= Approx(params.longitudinal.max_acceleration));
  // At top speed the anti-windup switches the drive on and off, so the speed stays very near the limit.
  CHECK(vehicle.state().speed == Approx(params.longitudinal.max_speed).margin(0.01));
  CHECK(vehicle.state().speed <= params.longitudinal.max_speed);
}

TEST_CASE(
  "Ackermann plant: with zero steering lag the wheels follow the "
  "command immediately",
  "[ackermann_plant]")
{
  auto params = default_params();
  params.steering_time_constant = 0.0;
  params.steering.max_steering_rate = 100.0;
  auto vehicle = stationary_vehicle(params);

  vehicle.step({ .acceleration = 0.0, .turn = 0.2 }, 0.01);

  CHECK(vehicle.actuators().turn == Approx(0.2));
}

TEST_CASE(
  "Ackermann plant: coasting uphill loses speed and coasting downhill "
  "gains it",
  "[ackermann_plant][terrain]")
{
  const control::Terrain incline{ .grade_east = 0.08 };
  sim::AckermannPlant uphill{ default_params(), { .x = 0, .y = 0, .yaw = 0.0, .speed = 8.0 }, incline };
  sim::AckermannPlant downhill{
    default_params(), { .x = 0, .y = 0, .yaw = std::numbers::pi, .speed = 8.0 }, incline
  };

  for (int i = 0; i < 200; ++i) {
    uphill.step({}, 0.01);
    downhill.step({}, 0.01);
  }

  const double gravity_along_slope = control::standard_gravity * std::sin(std::atan(0.08));
  CHECK(uphill.state().speed < 8.0 - 2.0 * gravity_along_slope * 0.9);
  CHECK(downhill.state().speed > 8.0 + 2.0 * gravity_along_slope * 0.5);
}

TEST_CASE(
  "Ackermann plant: a slope steeper than traction allows cannot be "
  "climbed and the vehicle does not roll back",
  "[ackermann_plant][terrain]")
{
  auto params = default_params();
  params.body.traction_coefficient = 0.3;
  sim::AckermannPlant vehicle{ params, { .x = 0, .y = 0, .yaw = 0.0, .speed = 0.0 }, { .grade_east = 0.5 } };

  for (int i = 0; i < 500; ++i) {
    vehicle.step({ .acceleration = params.longitudinal.max_acceleration, .turn = 0.0 }, 0.01);
  }

  CHECK(vehicle.state().speed == Approx(0.0).margin(1e-9));
  CHECK(vehicle.state().x == Approx(0.0).margin(1e-9));
  CHECK(vehicle.actuators().acceleration <= Approx(0.3 * control::standard_gravity * std::cos(std::atan(0.5))));
}

TEST_CASE("Ackermann plant: engine power limits acceleration at high speed", "[ackermann_plant][terrain]")
{
  auto params = default_params();
  params.body.max_drive_power = 15'000.0;
  sim::AckermannPlant vehicle{ params, { .x = 0, .y = 0, .yaw = 0.0, .speed = 15.0 } };

  for (int i = 0; i < 100; ++i) {
    vehicle.step({ .acceleration = params.longitudinal.max_acceleration, .turn = 0.0 }, 0.01);
  }

  CHECK(vehicle.actuators().acceleration <= Approx(15'000.0 / (params.body.mass * 15.0)));
}

TEST_CASE(
  "Ackermann plant: on grippy ground the vehicle does not slide "
  "(kinematic path)",
  "[ackermann_plant][slip]")
{
  auto vehicle = sim::AckermannPlant{ default_params(), { .x = 0, .y = 0, .yaw = 0.0, .speed = 6.0 } };

  for (int i = 0; i < 200; ++i) { vehicle.step({ .acceleration = 0.0, .turn = 0.2 }, 0.01); }

  CHECK(vehicle.lateral_slip() == Approx(0.0).margin(1e-9));
}

TEST_CASE(
  "Ackermann plant: a slick side slope makes the vehicle slide "
  "downhill off its heading",
  "[ackermann_plant][slip]")
{
  auto params = default_params();
  const control::Terrain side_slope{ .grade_north = 0.25 };// gravity pulls south (−y)
  const control::SurfaceField ice{ .grip = 0.1, .drag = 1.0, .patches = {} };

  sim::AckermannPlant icy{ params, { .x = 0, .y = 0, .yaw = 0.0, .speed = 4.0 }, side_slope, ice };
  sim::AckermannPlant grippy{ params, { .x = 0, .y = 0, .yaw = 0.0, .speed = 4.0 }, side_slope, {} };

  for (int i = 0; i < 300; ++i) {
    icy.step({ .acceleration = 0.0, .turn = 0.0 }, 0.01);
    grippy.step({ .acceleration = 0.0, .turn = 0.0 }, 0.01);
  }

  CHECK(icy.state().y < -0.5);// slid downhill (south)
  CHECK(grippy.state().y == Approx(0.0).margin(1e-6));// held the contour
}

TEST_CASE(
  "Ackermann plant: a sharp turn on ice understeers, drifting wide of "
  "the kinematic path",
  "[ackermann_plant][slip]")
{
  auto params = default_params();
  const control::SurfaceField ice{ .grip = 0.12, .drag = 1.0, .patches = {} };

  sim::AckermannPlant icy{ params, { .x = 0, .y = 0, .yaw = 0.0, .speed = 10.0 }, {}, ice };
  sim::AckermannPlant grippy{ params, { .x = 0, .y = 0, .yaw = 0.0, .speed = 10.0 }, {}, {} };

  for (int i = 0; i < 150; ++i) {
    icy.step({ .acceleration = 0.0, .turn = params.steering.max_steering_angle }, 0.01);
    grippy.step({ .acceleration = 0.0, .turn = params.steering.max_steering_angle }, 0.01);
  }

  // Understeer: on ice the vehicle turns less and goes farther straight ahead than with grip.
  CHECK(icy.state().yaw < 0.5 * grippy.state().yaw);
  CHECK(icy.state().x > grippy.state().x);
}

TEST_CASE("Ackermann plant: its IMU reads the cornering acceleration and yaw rate when the tires grip",
  "[ackermann_plant][imu]")
{
  const auto params = default_params();
  auto vehicle = sim::AckermannPlant{ params, { .x = 0, .y = 0, .yaw = 0.0, .speed = 6.0 } };

  for (int i = 0; i < 200; ++i) { vehicle.step({ .acceleration = 0.0, .turn = 0.2 }, 0.01); }

  const double speed = vehicle.state().speed;
  const double yaw_rate = speed * std::tan(vehicle.actuators().turn) / control::wheelbase(params.axles);
  CHECK(steady_imu(vehicle).yaw_rate == Approx(yaw_rate).epsilon(0.02));
  CHECK(steady_imu(vehicle).lateral_acceleration == Approx(speed * yaw_rate).epsilon(0.02));
}

namespace {
// Across an icy slope, heading east, with the ground rising to the north. Gravity pulls the vehicle to its right with
// about 0.78 m/s². The grip is about 1.06 m/s².
auto across_an_icy_slope() -> sim::AckermannPlant
{
  auto params = default_params();
  params.body.drag_area = 0.0;
  params.body.rolling_resistance = 0.0;
  const control::SurfaceField ice{ .grip = 0.12, .drag = 1.0, .patches = {} };
  return sim::AckermannPlant{
    params, { .x = 0, .y = 0, .yaw = 0.0, .speed = 5.0 }, control::Terrain{ .grade_north = 0.08 }, ice
  };
}

auto steered_yaw_rate(const sim::AckermannPlant& vehicle) -> double
{
  return vehicle.state().speed * std::tan(vehicle.actuators().turn) / control::wheelbase(vehicle.params().axles);
}
}// namespace

TEST_CASE("Ackermann plant: turning down a slope, its tires carry a turn gravity helps beyond their grip alone",
  "[ackermann_plant][imu]")
{
  // Right turn at 1.5 m/s². Gravity supplies 0.78 m/s² of it and the tires supply 0.72 m/s², within their grip. While
  // the steering moves, the yaw inertia asks more of the front tires than they have. They slide, and the turn catches
  // up in about a second.
  auto vehicle = across_an_icy_slope();

  for (int i = 0; i < 150; ++i) { vehicle.step({ .acceleration = 0.0, .turn = -0.16 }, 0.01); }

  CHECK(steady_imu(vehicle).yaw_rate == Approx(steered_yaw_rate(vehicle)).epsilon(0.05));
}

TEST_CASE("Ackermann plant: turning up a slope, it understeers once the turn and the slope together pass the grip",
  "[ackermann_plant][imu]")
{
  // Left turn at 0.6 m/s², within the grip alone. The tires also hold the 0.78 m/s² that the slope pulls the other way.
  auto vehicle = across_an_icy_slope();

  for (int i = 0; i < 60; ++i) { vehicle.step({ .acceleration = 0.0, .turn = 0.065 }, 0.01); }

  CHECK(steady_imu(vehicle).yaw_rate < 0.9 * steered_yaw_rate(vehicle));
}

TEST_CASE("Ackermann plant: on ice it understeers: its front tires slide, and it corners with their sliding grip",
  "[ackermann_plant][imu]")
{
  auto params = default_params();
  params.body.drag_area = 0.0;
  params.body.rolling_resistance = 0.0;
  const control::SurfaceField ice{ .grip = 0.12, .drag = 1.0, .patches = {} };
  sim::AckermannPlant icy{ params, { .x = 0, .y = 0, .yaw = 0.0, .speed = 10.0 }, {}, ice };

  for (int i = 0; i < 150; ++i) { icy.step({ .acceleration = 0.0, .turn = params.steering.max_steering_angle }, 0.01); }

  const double grip = params.body.traction_coefficient * 0.12 * control::standard_gravity;
  const double steered_yaw_rate = icy.state().speed * std::tan(icy.actuators().turn) / control::wheelbase(params.axles);
  CHECK(std::abs(steady_imu(icy).lateral_acceleration) <= grip + 1e-9);
  // The front axle slides and passes the sliding fraction of its grip, across its steered wheels. The rear axle carries
  // what balances the yaw.
  const double front_lateral_share = params.tires.sliding_fraction * std::cos(params.steering.max_steering_angle);
  CHECK(std::abs(steady_imu(icy).lateral_acceleration) > 0.9 * front_lateral_share * grip);
  CHECK(steady_imu(icy).yaw_rate < 0.5 * steered_yaw_rate);
  CHECK(std::abs(icy.lateral_slip()) < 0.1);// the heading follows the path with no spin
  CHECK(icy.state().speed > 9.0);
}

TEST_CASE("Ackermann plant: parked on a slope its IMU reads no acceleration", "[ackermann_plant][imu]")
{
  const control::Terrain uphill_east{ .grade_east = 0.2 };
  sim::AckermannPlant vehicle{ default_params(), { .x = 0, .y = 0, .yaw = 0.0, .speed = 0.0 }, uphill_east, {} };

  for (int i = 0; i < 50; ++i) { vehicle.step({ .acceleration = -1.0, .turn = 0.0 }, 0.01); }

  CHECK(steady_imu(vehicle).longitudinal_acceleration == Approx(0.0).margin(1e-9));
  CHECK(steady_imu(vehicle).lateral_acceleration == Approx(0.0).margin(1e-9));
}

TEST_CASE("Ackermann plant: on a slope its IMU senses less gravity pressing it onto the ground", "[ackermann_plant][imu]")
{
  const control::Terrain uphill_east{ .grade_east = 0.3 };
  sim::AckermannPlant vehicle{ default_params(), { .x = 0, .y = 0, .yaw = 0.0, .speed = 0.0 }, uphill_east, {} };

  vehicle.step({ .acceleration = -1.0, .turn = 0.0 }, 0.01);

  CHECK(steady_imu(vehicle).normal_gravity == Approx(control::standard_gravity * std::cos(std::atan(0.3))));
}

namespace {
const control::SurfaceField sheet_ice{ .grip = 0.12, .drag = 1.0, .patches = {} };
}// namespace

TEST_CASE("Ackermann plant: its driven wheels turn a little ahead of the ground while they grip",
  "[ackermann_plant][wheel_speed]")
{
  const auto params = default_params();
  sim::AckermannPlant vehicle{ params, { .x = 0, .y = 0, .yaw = 0.0, .speed = 2.0 } };

  for (int i = 0; i < 200; ++i) { vehicle.step({ .acceleration = 2.0, .turn = 0.1 }, 0.01); }

  CHECK(vehicle.wheel_speed() > vehicle.state().speed);
  CHECK(vehicle.wheel_speed() < 1.02 * vehicle.state().speed);
}

TEST_CASE("Ackermann plant: full throttle on ice spins the driven wheels faster than the ground",
  "[ackermann_plant][wheel_speed]")
{
  const auto params = default_params();
  sim::AckermannPlant vehicle{ params, { .x = 0, .y = 0, .yaw = 0.0, .speed = 2.0 }, {}, sheet_ice };

  for (int i = 0; i < 100; ++i) { vehicle.step({ .acceleration = params.longitudinal.max_acceleration, .turn = 0.0 }, 0.01); }

  CHECK(vehicle.wheel_speed() > vehicle.state().speed + 1.0);
  CHECK(vehicle.wheel_speed() <= params.longitudinal.max_speed);
}

TEST_CASE("Ackermann plant: hard braking on ice locks the wheels", "[ackermann_plant][wheel_speed]")
{
  const auto params = default_params();
  sim::AckermannPlant vehicle{ params, { .x = 0, .y = 0, .yaw = 0.0, .speed = 10.0 }, {}, sheet_ice };

  for (int i = 0; i < 100; ++i) { vehicle.step({ .acceleration = -params.longitudinal.max_deceleration, .turn = 0.0 }, 0.01); }

  CHECK(vehicle.state().speed > 5.0);
  CHECK(vehicle.wheel_speed() == Approx(0.0).margin(1e-9));
}

TEST_CASE("Ackermann plant: spinning wheels grip again once the throttle eases", "[ackermann_plant][wheel_speed]")
{
  const auto params = default_params();
  sim::AckermannPlant vehicle{ params, { .x = 0, .y = 0, .yaw = 0.0, .speed = 2.0 }, {}, sheet_ice };

  for (int i = 0; i < 100; ++i) { vehicle.step({ .acceleration = params.longitudinal.max_acceleration, .turn = 0.0 }, 0.01); }
  // The drag of the tire slows the wheels to the ground speed in about two seconds.
  for (int i = 0; i < 400; ++i) { vehicle.step({ .acceleration = 0.0, .turn = 0.0 }, 0.01); }

  CHECK(vehicle.wheel_speed() == Approx(vehicle.state().speed).epsilon(0.01));
}

TEST_CASE("Ackermann plant: its drive sensor reads the drive the tires pass while they grip", "[ackermann_plant][drive]")
{
  const auto params = default_params();
  sim::AckermannPlant vehicle{ params, { .x = 0, .y = 0, .yaw = 0.0, .speed = 2.0 } };

  for (int i = 0; i < 100; ++i) { vehicle.step({ .acceleration = 1.0, .turn = 0.0 }, 0.01); }

  CHECK(vehicle.applied_drive() == Approx(vehicle.actuators().acceleration).margin(1e-9));
  CHECK(vehicle.applied_drive() > 0.9);
}

TEST_CASE("Ackermann plant: its drive sensor reads the motor's drive, more than the tires pass while they spin",
  "[ackermann_plant][drive]")
{
  const auto params = default_params();
  sim::AckermannPlant vehicle{ params, { .x = 0, .y = 0, .yaw = 0.0, .speed = 2.0 }, {}, sheet_ice };

  for (int i = 0; i < 100; ++i) { vehicle.step({ .acceleration = params.longitudinal.max_acceleration, .turn = 0.0 }, 0.01); }

  CHECK(vehicle.applied_drive() > vehicle.actuators().acceleration + 0.5);
}

TEST_CASE("Ackermann plant: on ice at full lock it reports its front axle sliding and its rear axle gripping",
  "[ackermann_plant][contact_mode]")
{
  const auto params = default_params();
  const control::SurfaceField ice{ .grip = 0.12, .drag = 1.0, .patches = {} };
  sim::AckermannPlant icy{ params, { .x = 0, .y = 0, .yaw = 0.0, .speed = 10.0 }, {}, ice };

  for (int i = 0; i < 150; ++i) { icy.step({ .acceleration = 0.0, .turn = params.steering.max_steering_angle }, 0.01); }

  CHECK(icy.axle_contact_modes().front == sim::ContactMode::slides);
  CHECK(icy.axle_contact_modes().rear == sim::ContactMode::grips);
}

TEST_CASE("Ackermann plant: under hard braking on ice it reports both axles locked", "[ackermann_plant][contact_mode]")
{
  const auto params = default_params();
  sim::AckermannPlant vehicle{ params, { .x = 0, .y = 0, .yaw = 0.0, .speed = 10.0 }, {}, sheet_ice };

  for (int i = 0; i < 100; ++i) { vehicle.step({ .acceleration = -params.longitudinal.max_deceleration, .turn = 0.0 }, 0.01); }

  CHECK(vehicle.axle_contact_modes().front == sim::ContactMode::locks);
  CHECK(vehicle.axle_contact_modes().rear == sim::ContactMode::locks);
}

TEST_CASE("Ackermann plant: its IMU reports in its own axes: turned a quarter turn left, it reads the cornering "
          "acceleration on its x axis",
  "[ackermann_plant][imu]")
{
  auto params = default_params();
  params.chassis.imu = mount_at(0.0, 0.0, 0.6, std::numbers::pi / 2.0);
  auto vehicle = sim::AckermannPlant{ params, { .x = 0, .y = 0, .yaw = 0.0, .speed = 6.0 } };

  for (int i = 0; i < 200; ++i) { vehicle.step({ .acceleration = 0.0, .turn = 0.2 }, 0.01); }

  const double yaw_rate = steered_yaw_rate(vehicle);
  CHECK(vehicle.imu().acceleration.x() == Approx(vehicle.state().speed * yaw_rate).epsilon(0.02));
  CHECK(vehicle.imu().angular_rate.z() == Approx(yaw_rate).epsilon(0.02));
}

TEST_CASE("Ackermann plant: its IMU ahead of the rear axle reads the centripetal acceleration of its mount in a steady "
          "turn",
  "[ackermann_plant][imu]")
{
  auto params = default_params();
  params.body.drag_area = 0.0;
  params.body.rolling_resistance = 0.0;
  params.chassis.imu = mount_at(1.2, 0.0, 0.8, 0.0);
  auto vehicle = sim::AckermannPlant{ params, { .x = 0, .y = 0, .yaw = 0.0, .speed = 6.0 } };

  for (int i = 0; i < 300; ++i) { vehicle.step({ .acceleration = 0.0, .turn = 0.2 }, 0.01); }

  const double yaw_rate = steered_yaw_rate(vehicle);
  CHECK(vehicle.imu().acceleration.x() == Approx(-yaw_rate * yaw_rate * 1.2).epsilon(0.05));
  CHECK(vehicle.imu().acceleration.y() == Approx(vehicle.state().speed * yaw_rate).epsilon(0.02));
}


namespace {
constexpr auto reverse = control::TravelDirection::reverse;

void run(sim::AckermannPlant& vehicle, const control::DriveCommand& command, double seconds)
{
  constexpr double dt = 0.01;
  for (int i = 0; i < static_cast<int>(seconds / dt); ++i) { vehicle.step(command, dt); }
}
}// namespace

TEST_CASE("Ackermann plant: drive in reverse gear backs the vehicle up, to its top speed in reverse",
  "[ackermann_plant][reverse]")
{
  const auto& params = shipped::f150().plant;
  sim::AckermannPlant vehicle{ params, {} };

  run(vehicle, { .acceleration = 1.5, .direction = reverse }, 5.0);

  CHECK(vehicle.travel_direction() == reverse);
  CHECK(vehicle.state().x < -5.0);
  CHECK(vehicle.state().speed == Approx(-params.longitudinal.max_reverse_speed).margin(0.01));
  CHECK(vehicle.state().speed >= -params.longitudinal.max_reverse_speed);
  CHECK(vehicle.wheel_speed() < 0.0);
}

TEST_CASE("Ackermann plant: the brakes stop a vehicle that backs up, and do not push it forward",
  "[ackermann_plant][reverse]")
{
  sim::AckermannPlant vehicle{ shipped::f150().plant, { .speed = -2.0 } };

  double fastest = vehicle.state().speed;
  double most_acceleration = 0.0;
  for (int i = 0; i < 300; ++i) {
    vehicle.step({ .acceleration = -3.0, .turn = 0.2, .direction = reverse }, 0.01);
    fastest = std::max(fastest, vehicle.state().speed);
    most_acceleration = std::max(most_acceleration, vehicle.net_acceleration());
  }

  CHECK(vehicle.state().speed == Approx(0.0).margin(1e-9));
  CHECK(fastest <= 1e-9);
  CHECK(most_acceleration > 2.0);
}

TEST_CASE("Ackermann plant: with its wheels to the left, a vehicle that backs up turns its nose to the right",
  "[ackermann_plant][reverse]")
{
  sim::AckermannPlant vehicle{ shipped::f150().plant, {} };

  run(vehicle, { .acceleration = 1.0, .turn = 0.3, .direction = reverse }, 5.0);

  CHECK(vehicle.actuators().turn == Approx(0.3));
  CHECK(vehicle.state().yaw < -0.3);
  CHECK(vehicle.state().y > 1.0);// the tail goes to the left
}

TEST_CASE("Ackermann plant: the brakes hold the vehicle on a 15% slope in both gears", "[ackermann_plant][reverse]")
{
  const auto direction = GENERATE(control::TravelDirection::forward, control::TravelDirection::reverse);
  const double yaw = GENERATE(0.0, std::numbers::pi);
  sim::AckermannPlant vehicle{ shipped::f150().plant, { .yaw = yaw }, { .grade_east = 0.15 } };

  run(vehicle, { .acceleration = -3.0, .direction = direction }, 1.0);// the brakes build up
  const double held_at = vehicle.state().x;

  run(vehicle, { .acceleration = -3.0, .direction = direction }, 5.0);

  CHECK(vehicle.state().x == Approx(held_at).margin(0.005));
  CHECK(vehicle.state().speed == Approx(0.0).margin(1e-3));
}

TEST_CASE("Ackermann plant: too much drive in reverse on ice spins the wheels backward", "[ackermann_plant][reverse]")
{
  sim::AckermannPlant vehicle{ shipped::f150().plant, {}, {}, { .grip = 0.1 } };

  run(vehicle, { .acceleration = 3.5, .direction = reverse }, 1.0);

  CHECK(vehicle.state().speed < 0.0);
  CHECK(vehicle.wheel_speed() < vehicle.state().speed - 0.1);
  CHECK(vehicle.axle_contact_modes().rear == sim::ContactMode::spins);
}

TEST_CASE("Ackermann plant: hard braking in reverse unloads the front axle, and its wheels lock first",
  "[ackermann_plant][reverse]")
{
  auto params = shipped::f150().plant;
  params.longitudinal.max_reverse_speed = 10.0;
  sim::AckermannPlant backward{ params, { .speed = -10.0 }, {}, { .grip = 0.5 } };

  run(backward, { .acceleration = -4.0, .direction = reverse }, 1.0);

  REQUIRE(backward.state().speed < -1.0);
  CHECK(backward.axle_contact_modes().front == sim::ContactMode::locks);
  CHECK(backward.axle_contact_modes().rear == sim::ContactMode::grips);
}

TEST_CASE("Ackermann plant: power limits the drive in reverse", "[ackermann_plant][reverse]")
{
  auto params = shipped::f150().plant;
  params.longitudinal.max_reverse_speed = 10.0;
  params.body.max_drive_power = 20'000.0;
  sim::AckermannPlant vehicle{ params, { .speed = -8.0 } };

  run(vehicle, { .acceleration = 3.0, .direction = reverse }, 0.5);

  CHECK(vehicle.applied_drive() < 0.0);
  CHECK(vehicle.applied_drive() >= Approx(-20'000.0 / (params.body.mass * 8.0)));
}

TEST_CASE("Ackermann plant: a vehicle that drives forward coasts when it is asked to drive in reverse",
  "[ackermann_plant][reverse]")
{
  sim::AckermannPlant asked{ shipped::f150().plant, { .speed = 5.0 } };
  sim::AckermannPlant coasting{ shipped::f150().plant, { .speed = 5.0 } };

  run(asked, { .acceleration = 2.0, .direction = reverse }, 1.0);
  run(coasting, {}, 1.0);

  CHECK(asked.travel_direction() == control::TravelDirection::forward);
  CHECK(asked.state().speed == Approx(coasting.state().speed));
}

TEST_CASE("Ackermann plant: after the brakes stopped it, the vehicle takes the reverse gear", "[ackermann_plant][reverse]")
{
  sim::AckermannPlant vehicle{ shipped::f150().plant, { .speed = 5.0 } };

  run(vehicle, { .acceleration = -4.0, .direction = reverse }, 3.0);
  REQUIRE(vehicle.state().speed == Approx(0.0).margin(1e-9));
  run(vehicle, { .acceleration = 1.0, .direction = reverse }, 2.0);

  CHECK(vehicle.state().speed < -0.5);
}

TEST_CASE("Ackermann plant: a reset at rest puts it in forward gear", "[ackermann_plant][reverse]")
{
  sim::AckermannPlant vehicle{ shipped::f150().plant, { .speed = -1.0 } };
  REQUIRE(vehicle.travel_direction() == reverse);

  vehicle.reset({});

  CHECK(vehicle.travel_direction() == control::TravelDirection::forward);
}

// The top speed is that of base_link. The steered wheels roll faster than it, on a wider circle.
TEST_CASE("Ackermann plant: at its top speed in reverse at full lock, the wheels roll and do not seem to slip",
  "[ackermann_plant][reverse]")
{
  const auto& params = shipped::f150().plant;
  sim::AckermannPlant vehicle{ params, {} };
  const double lock = params.steering.max_steering_angle;

  for (int i = 0; i < 1200; ++i) { vehicle.step({ .acceleration = 1.0, .turn = lock, .direction = reverse }, 0.01); }

  REQUIRE(vehicle.state().speed == Approx(-params.longitudinal.max_reverse_speed).margin(0.01));
  CHECK(vehicle.wheel_speed() == Approx(vehicle.state().speed).epsilon(0.01));
  CHECK(vehicle.wheel_speed() <= vehicle.state().speed);
}
