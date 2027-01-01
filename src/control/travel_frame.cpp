#include "control/travel_frame.hpp"

#include <algorithm>
#include <numbers>
#include <utility>

namespace control {

namespace {
  // `pose` in base_link, in base_link turned by 180°. The rotation is exact, so two of them give the same pose.
  auto turned(const Eigen::Isometry3d& pose) -> Eigen::Isometry3d
  {
    Eigen::Isometry3d result = pose;
    result.matrix().topRows<2>() = -pose.matrix().topRows<2>();
    return result;
  }

  auto turn_in_other_frame(double turn, TurnInput turn_input) -> double
  {
    return turn_input == TurnInput::steering_angle ? -turn : turn;
  }

  auto in_travel_frame(ImuReading imu) -> ImuReading
  {
    imu.longitudinal_acceleration = -imu.longitudinal_acceleration;
    imu.lateral_acceleration = -imu.lateral_acceleration;
    imu.longitudinal_gravity = -imu.longitudinal_gravity;
    imu.lateral_gravity = -imu.lateral_gravity;
    return imu;
  }

  auto in_travel_frame(DriveMeasurement drive) -> DriveMeasurement
  {
    drive.value = -drive.value;
    if (drive.sides) { drive.sides = SideDrives{ .left = -drive.sides->right, .right = -drive.sides->left }; }
    return drive;
  }
}// namespace

auto in_travel_frame(VehicleState state) -> VehicleState
{
  state.yaw += std::numbers::pi;
  state.speed = -state.speed;
  return state;
}

auto in_travel_frame(ControlCycleInput input, TurnInput turn_input) -> ControlCycleInput
{
  input.estimate.state = in_travel_frame(input.estimate.state);
  if (input.imu) { input.imu = in_travel_frame(*input.imu); }
  if (input.turn) { input.turn->value = turn_in_other_frame(input.turn->value, turn_input); }
  if (input.wheel_speed) { input.wheel_speed->value = -input.wheel_speed->value; }
  if (input.drive) { input.drive = in_travel_frame(*input.drive); }
  return input;
}

auto in_body_frame(VehicleState state) -> VehicleState
{
  state.yaw -= std::numbers::pi;
  state.speed = -state.speed;
  return state;
}

auto in_body_frame(const ControlInput& input, TurnInput turn_input) -> ControlInput
{
  return { .acceleration = -input.acceleration, .turn = turn_in_other_frame(input.turn, turn_input) };
}

auto in_body_frame(ReferenceTrajectory reference) -> ReferenceTrajectory
{
  for (auto& point : reference.points) {
    point.yaw -= std::numbers::pi;
    point.speed = -point.speed;
    point.curvature = -point.curvature;
  }
  return reference;
}

auto in_body_frame(ControllerOutput output, TurnInput turn_input) -> ControllerOutput
{
  output.command = in_body_frame(output.command, turn_input);
  for (auto& state : output.predicted_states) { state = in_body_frame(state); }
  for (auto& input : output.predicted_inputs) { input = in_body_frame(input, turn_input); }
  return output;
}

auto in_body_frame(const DriveCommand& command) -> DriveCommand
{
  return { .acceleration = command.acceleration, .turn = -command.turn, .direction = TravelDirection::reverse };
}

auto in_body_frame(const SideDriveCommand& command) -> SideDriveCommand
{
  return { .speed = -command.speed, .acceleration = -command.acceleration, .yaw_rate = command.yaw_rate };
}

auto in_body_frame(const GuidedCommand& command) -> GuidedCommand
{
  return { .speed = -command.speed, .yaw_rate = command.yaw_rate };
}

auto mirrored(Chassis chassis) -> Chassis
{
  chassis.center_of_mass = turned(chassis.center_of_mass);
  chassis.imu = turned(chassis.imu);
  chassis.gnss_antenna = turned(chassis.gnss_antenna);
  for (auto& corner : chassis.outline) { corner = -corner; }
  return chassis;
}

auto mirrored(const Axles& axles) -> Axles
{
  return { .front = turned(axles.front),
    .rear = turned(axles.rear),
    .front_left = turned(axles.front_left),
    .front_right = turned(axles.front_right),
    .rear_left = turned(axles.rear_left),
    .rear_right = turned(axles.rear_right) };
}

auto mirrored(const Sides& sides) -> Sides
{
  return { .left = turned(sides.right), .right = turned(sides.left), .contact_length = sides.contact_length };
}

auto mirrored(AxleGripLayout vehicle) -> AxleGripLayout
{
  vehicle.chassis = mirrored(std::move(vehicle.chassis));
  vehicle.axles = mirrored(vehicle.axles);
  return vehicle;
}

auto mirrored(SideGripLayout vehicle) -> SideGripLayout
{
  vehicle.chassis = mirrored(std::move(vehicle.chassis));
  vehicle.sides = mirrored(vehicle.sides);
  return vehicle;
}

auto mirrored(const TippingGeometry& geometry) -> TippingGeometry
{
  return { .behind = geometry.ahead,
    .ahead = geometry.behind,
    .right = geometry.left,
    .left = geometry.right,
    .height = geometry.height };
}

auto mirrored(const costmap::Footprint& footprint) -> costmap::Footprint { return footprint.turned(); }

auto mirrored(LongitudinalLimits limits) -> LongitudinalLimits
{
  std::swap(limits.max_speed, limits.max_reverse_speed);
  return limits;
}

auto mirrored(GroundCapability ground) -> GroundCapability
{
  ground.limits = mirrored(ground.limits);
  if (ground.axles) { ground.axles = mirrored(std::move(*ground.axles)); }
  if (ground.sides) { ground.sides = mirrored(std::move(*ground.sides)); }
  if (ground.tipping) { ground.tipping = mirrored(*ground.tipping); }
  return ground;
}

auto mirrored(SpeedProfileParams profile) -> SpeedProfileParams
{
  profile.cruise_speed = std::min(profile.cruise_speed, profile.max_reverse_speed);
  if (profile.ground) { profile.ground = mirrored(std::move(*profile.ground)); }
  return profile;
}

}// namespace control
