#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>

#include <Eigen/Dense>

#include "control/ackermann_model.hpp"
#include "control/axle_grip.hpp"
#include "control/motion_model.hpp"
#include "control/side_grip.hpp"
#include "control/slip_angle.hpp"
#include "control/travel_frame.hpp"

using Catch::Approx;
using control::TurnInput;

namespace {
constexpr double pi = std::numbers::pi;

auto cycle_input() -> control::ControlCycleInput
{
  control::ControlCycleInput input{ .time = 2.0,
    .elapsed = 0.05,
    .estimate = control::exact_estimate({ .x = 3.0, .y = -4.0, .yaw = 0.3, .speed = -1.5 }, 1.9) };
  input.estimate.slope = control::GroundSlope{ .east = 0.1, .north = -0.05 };
  input.imu = control::ImuReading{ .longitudinal_acceleration = -0.7,
    .lateral_acceleration = 0.2,
    .yaw_rate = 0.4,
    .yaw_acceleration = 0.1,
    .lateral_lag = 0.03,
    .longitudinal_gravity = -0.9,
    .lateral_gravity = 0.5,
    .normal_gravity = 9.7 };
  input.turn = control::Reading{ .value = 0.25, .standard_deviation = 0.01 };
  input.wheel_speed = control::Reading{ .value = -1.6, .standard_deviation = 0.02 };
  input.drive = control::DriveMeasurement{ .value = -0.8, .sides = control::SideDrives{ .left = -0.5, .right = -0.3 } };
  return input;
}

// A vehicle whose center of mass is not midway and whose yaw inertia and height are not trivial.
auto uneven_vehicle() -> control::AxleGripLayout
{
  control::AxleGripLayout vehicle;
  vehicle.chassis.center_of_mass = control::pose_at(1.1, 0.1, 0.7);
  return vehicle;
}

struct AxleForces
{
  double front{};
  double rear{};
};

// The side forces on the axles and their loads, from the balance of moments about the center of mass. `to_front` and
// `to_rear` are the positions of the axles along the direction of travel from the center of mass.
auto side_force_balance(double to_front, double to_rear, double lateral_at_center, double yaw_moment) -> AxleForces
{
  const double front = (yaw_moment - to_rear * lateral_at_center) / (to_front - to_rear);
  return { .front = front, .rear = lateral_at_center - front };
}
}// namespace

TEST_CASE("Travel frame: a vehicle that backs up drives forward with its heading turned by 180°", "[travel_frame]")
{
  const auto travel = control::in_travel_frame(cycle_input(), TurnInput::steering_angle);

  CHECK(travel.estimate.state.x == 3.0);
  CHECK(travel.estimate.state.y == -4.0);
  CHECK(travel.estimate.state.yaw == Approx(0.3 + pi));
  CHECK(travel.estimate.state.speed == 1.5);
  CHECK(travel.wheel_speed->value == 1.6);
  CHECK(travel.wheel_speed->standard_deviation == 0.02);
  CHECK(travel.drive->value == 0.8);
}

TEST_CASE("Travel frame: an IMU reads the accelerations and gravity the other way round, and the same yaw rate",
  "[travel_frame]")
{
  const auto imu = *control::in_travel_frame(cycle_input(), TurnInput::steering_angle).imu;

  CHECK(imu.longitudinal_acceleration == 0.7);
  CHECK(imu.lateral_acceleration == -0.2);
  CHECK(imu.longitudinal_gravity == 0.9);
  CHECK(imu.lateral_gravity == -0.5);
  CHECK(imu.normal_gravity == 9.7);
  CHECK(imu.yaw_rate == 0.4);
  CHECK(imu.yaw_acceleration == 0.1);
  CHECK(imu.lateral_lag == 0.03);
}

TEST_CASE("Travel frame: a steering angle changes its sign, and a yaw rate does not", "[travel_frame]")
{
  CHECK(control::in_travel_frame(cycle_input(), TurnInput::steering_angle).turn->value == -0.25);
  CHECK(control::in_travel_frame(cycle_input(), TurnInput::yaw_rate).turn->value == 0.25);
}

TEST_CASE("Travel frame: the left side of a vehicle that backs up is on the right of its travel", "[travel_frame]")
{
  const auto sides = *control::in_travel_frame(cycle_input(), TurnInput::yaw_rate).drive->sides;

  CHECK(sides.left == 0.3);
  CHECK(sides.right == 0.5);
}

TEST_CASE("Travel frame: the slope of the ground is uphill along the travel when the tail points uphill",
  "[travel_frame]")
{
  const auto body = cycle_input();
  const auto travel = control::in_travel_frame(body, TurnInput::steering_angle);

  CHECK(travel.estimate.slope->along(travel.estimate.state.yaw)
        == Approx(-body.estimate.slope->along(body.estimate.state.yaw)));
}

TEST_CASE("Travel frame: a state and a command are the same after the way there and back", "[travel_frame]")
{
  const control::VehicleState state{ .x = 1.0, .y = 2.0, .yaw = -0.4, .speed = -1.2 };
  const auto back = control::in_body_frame(control::in_travel_frame(state));
  CHECK(back.x == state.x);
  CHECK(back.y == state.y);
  CHECK(back.yaw == Approx(state.yaw));
  CHECK(back.speed == state.speed);

  const auto turn_input = GENERATE(TurnInput::steering_angle, TurnInput::yaw_rate);
  const control::ControlInput command{ .acceleration = 0.7, .turn = 0.2 };
  CHECK(control::in_body_frame(control::in_body_frame(command, turn_input), turn_input) == command);
}

TEST_CASE("Travel frame: the commands of the drives ask for a movement toward the tail", "[travel_frame]")
{
  const auto direct = control::in_body_frame(control::DriveCommand{ .acceleration = 1.0, .turn = 0.2 });
  CHECK(direct
        == control::DriveCommand{
          .acceleration = 1.0, .turn = -0.2, .direction = control::TravelDirection::reverse });

  const auto sides = control::in_body_frame(control::SideDriveCommand{ .speed = 1.5, .acceleration = 0.5, .yaw_rate = 0.3 });
  CHECK(sides.speed == -1.5);
  CHECK(sides.acceleration == -0.5);
  CHECK(sides.yaw_rate == 0.3);

  const auto guided = control::in_body_frame(control::GuidedCommand{ .speed = 1.5, .yaw_rate = 0.3 });
  CHECK(guided == control::GuidedCommand{ .speed = -1.5, .yaw_rate = 0.3 });
}

// Backward with the wheels to the left, the nose goes to the right.
TEST_CASE("Travel frame: the kinematic model moves the turned vehicle as the vehicle itself moves", "[travel_frame]")
{
  const control::AckermannModel model;
  const control::VehicleState body{ .x = 1.0, .y = 2.0, .yaw = 0.5, .speed = -1.5 };
  const control::ControlInput command{ .acceleration = -0.6, .turn = 0.3 };

  const auto moved = control::step(model, body, command, 0.5);
  const auto travel =
    control::step(model, control::in_travel_frame(body), control::in_body_frame(command, TurnInput::steering_angle), 0.5);
  const auto back = control::in_body_frame(travel);

  CHECK(moved.yaw < body.yaw);
  CHECK(back.x == Approx(moved.x));
  CHECK(back.y == Approx(moved.y));
  CHECK(back.yaw == Approx(moved.yaw));
  CHECK(back.speed == Approx(moved.speed));
}

TEST_CASE("Travel frame: a vehicle that is mirrored twice is the same vehicle", "[travel_frame]")
{
  const auto vehicle = uneven_vehicle();
  CHECK(control::mirrored(control::mirrored(vehicle)) == vehicle);

  control::SideGripLayout on_sides;
  on_sides.chassis.center_of_mass = control::pose_at(0.1, 0.05, 0.4);
  CHECK(control::mirrored(control::mirrored(on_sides)) == on_sides);

  const control::LongitudinalLimits limits{ .max_speed = 20.0, .max_reverse_speed = 1.5 };
  CHECK(control::mirrored(limits).max_speed == 1.5);
  CHECK(control::mirrored(control::mirrored(limits)) == limits);
}

TEST_CASE("Travel frame: the axles of a mirrored vehicle carry the loads of a force balance", "[travel_frame][grip]")
{
  const auto vehicle = uneven_vehicle();
  const auto mirrored = control::mirrored(vehicle);
  const double drive = GENERATE(0.0, 1.5, -3.0);// along the travel

  const auto shares = control::axle_shares(mirrored, drive, 8.0);

  // In the body frame, the front axle is 2.7 m ahead of the rear axle, and a drive in reverse pushes toward the tail.
  const double front = (control::standard_gravity * 1.1 - 0.7 * -drive) / 2.7;
  const double rear = control::standard_gravity - front;
  CHECK(control::standard_gravity * shares.front.load + control::standard_gravity * shares.front.load_transfer * drive
        == Approx(front));
  CHECK(control::standard_gravity * shares.rear.load + control::standard_gravity * shares.rear.load_transfer * drive
        == Approx(rear));
}

TEST_CASE("Travel frame: the axles of a mirrored vehicle carry the side forces of a force balance",
  "[travel_frame][grip]")
{
  const auto vehicle = uneven_vehicle();
  const auto shares = control::axle_shares(control::mirrored(vehicle), 0.5, 8.0);
  const double lateral = 1.2;// [m/s²] of the rear axle, to the left of the travel
  const double yaw_acceleration = 0.8;
  const double radius_squared = control::yaw_inertia(vehicle.chassis) / vehicle.mass;

  // Along the travel, the center of mass is 1.1 m behind the rear axle and the front axle is 1.6 m behind that.
  const auto expected = side_force_balance(
    -1.6, 1.1, lateral - 1.1 * yaw_acceleration, radius_squared * yaw_acceleration);

  CHECK(shares.front.lateral * lateral + shares.front.yaw * yaw_acceleration == Approx(expected.front));
  CHECK(shares.rear.lateral * lateral + shares.rear.yaw * yaw_acceleration == Approx(expected.rear));
}

TEST_CASE("Travel frame: a mirrored vehicle brakes with the brake balance of its real front axle", "[travel_frame][grip]")
{
  const auto vehicle = uneven_vehicle();
  const auto shares = control::axle_shares(control::mirrored(vehicle), -2.0, 8.0);

  CHECK(shares.front.longitudinal == Approx(vehicle.front_brake_share));
}

// The yaw rate of a bicycle whose front axle slips more than its rear axle, from the movement of its two axles.
TEST_CASE("Travel frame: the slip angles of a mirrored vehicle change its turn as its axles move", "[travel_frame][grip]")
{
  const auto vehicle = control::mirrored(uneven_vehicle());
  constexpr double stiffness = 20.0;
  constexpr double speed = 1.5;
  const control::ImuReading imu{ .lateral_acceleration = 1.0 };
  const auto angles = control::linear_slip_angles(vehicle, stiffness, imu);
  // Each axle moves sideways at minus the speed times its slip angle. The front axle is 2.7 m behind the rear axle.
  const double loss = -speed * (angles.front - angles.rear) / 2.7;

  control::SlipAngleAllowance allowance{
    { .cornering_stiffness = stiffness, .cornering_stiffness_tolerance = 0.0, .margin = 1.0, .axle_mismatch = 0.0 }
  };
  allowance.update(vehicle, imu, speed, 0.05);

  CHECK(allowance.yaw_rate(1.0) == Approx(std::max(0.0, loss)).margin(1e-12));
  CHECK(allowance.yaw_rate(-1.0) == Approx(std::max(0.0, -loss)).margin(1e-12));
}

TEST_CASE("Travel frame: a mirrored vehicle on sides keeps its track width and the load of each side",
  "[travel_frame][grip]")
{
  control::SideGripLayout vehicle;
  vehicle.chassis.center_of_mass = control::pose_at(0.1, 0.05, 0.4);
  const auto mirrored = control::mirrored(vehicle);

  CHECK(control::track_width(mirrored.sides) == control::track_width(vehicle.sides));
  CHECK(control::side_shares(mirrored).right.load == Approx(control::side_shares(vehicle).left.load));
}

TEST_CASE("Travel frame: the plan of a vehicle that backs up has the top speed and the tipping edges of its travel",
  "[travel_frame]")
{
  control::SpeedProfileParams profile{ .cruise_speed = 8.0, .max_reverse_speed = 1.5 };
  profile.ground = control::GroundCapability{ .tipping = control::TippingGeometry{
                                                .behind = 1.0, .ahead = 2.0, .right = 0.7, .left = 0.8, .height = 0.6 } };

  const auto backward = control::mirrored(profile);

  CHECK(backward.cruise_speed == 1.5);
  CHECK(backward.ground->limits.max_speed == profile.ground->limits.max_reverse_speed);
  CHECK(*backward.ground->tipping
        == control::TippingGeometry{ .behind = 2.0, .ahead = 1.0, .right = 0.8, .left = 0.7, .height = 0.6 });
}

TEST_CASE("Travel frame: the outline of a vehicle covers the same ground on its heading and on its travel",
  "[travel_frame]")
{
  const costmap::Footprint footprint{ .outline = { { -1.0, -0.9 }, { 3.7, -0.9 }, { 3.7, 0.9 }, { -1.0, 0.9 } } };
  const auto mirrored = control::mirrored(footprint);

  CHECK(mirrored.contains({ .x = -3.5, .y = 0.0 }));
  CHECK_FALSE(mirrored.contains({ .x = 3.5, .y = 0.0 }));
  CHECK(control::mirrored(mirrored) == footprint);
}
