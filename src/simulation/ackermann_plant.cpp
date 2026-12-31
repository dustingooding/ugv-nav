#include "sim/ackermann_plant.hpp"

#include <algorithm>
#include <array>
#include <cmath>

#include "sim/surface_contact.hpp"

namespace sim {

using control::axle_loads;
using control::AxleContacts;
using control::AxlePair;
using control::ControlInput;
using control::DriveCommand;
using control::DrivenAxles;
using control::power_limited_drive;
using control::standard_gravity;
using control::SurfaceField;
using control::Terrain;
using control::VehicleBody;
using control::VehicleState;
using control::yaw_inertia;

namespace {
  // Rate at which a first-order lag moves `current` toward `target`. A zero time constant reaches the target at once.
  auto first_order_rate(double current, double target, double time_constant, double dt) -> double
  {
    return (target - current) / std::max(time_constant, dt);
  }

  constexpr std::size_t front = 0;
  constexpr std::size_t rear = 1;
  constexpr std::size_t axle_count = 2;

  auto planar(const Eigen::Isometry3d& pose) -> Eigen::Vector2d
  {
    return pose.translation().head<2>();
  }
}// namespace

AckermannPlant::AckermannPlant(AckermannPlantParams params,
  VehicleState initial_state,
  Terrain terrain,
  SurfaceField surface)
  : params_{ params }, state_{ initial_state }, terrain_{ std::move(terrain) }, surface_{ std::move(surface) },
    body_{ make_wheeled_body_state(terrain_, initial_state, axle_count) },
    direction_{ moving_direction(initial_state.speed) }
{}

void AckermannPlant::step(const DriveCommand& command, double dt)
{
  direction_ = gear_after_request(direction_, command.direction, state_.speed);
  // The motor does not drive against the gear that the driver asks for. The brakes work in each gear.
  const bool in_gear = direction_ == command.direction;
  update_steering(command.turn, dt);
  update_drive_request(in_gear ? command.acceleration : std::min(command.acceleration, 0.0), dt);

  const auto front_ground = ground_under(params_.axles.front);
  const auto rear_ground = ground_under(params_.axles.rear);
  const auto frame = contact_frame(terrain_, state_.x, state_.y, state_.yaw);
  const double normal_gravity = standard_gravity * frame.normal.z();
  const auto loads = axle_loads(params_.chassis, params_.axles, normal_gravity, longitudinal_force_);
  const AxleContacts contacts{
    .front = { .load = loads.front, .grip = front_ground.traction_coefficient * loads.front },
    .rear = { .load = loads.rear, .grip = rear_ground.traction_coefficient * loads.rear },
  };
  applied_drive_ = sign_of(direction_) * power_limited(drive_request_);
  const auto torques = axle_torques(applied_drive_, contacts);

  const double wheel_inertia_ratio = params_.tires.wheel_inertia_ratio / static_cast<double>(axle_count);
  const std::array<WheelInput, axle_count> wheels{
    WheelInput{ .position = planar(params_.axles.front),
      .steer = actuators_.turn,
      .torque = torques.front,
      .load = loads.front,
      .traction_coefficient = front_ground.traction_coefficient,
      .rolling_resistance = front_ground.rolling_resistance,
      .inertia_ratio = wheel_inertia_ratio },
    WheelInput{ .position = planar(params_.axles.rear),
      .steer = 0.0,
      .torque = torques.rear,
      .load = loads.rear,
      .traction_coefficient = rear_ground.traction_coefficient,
      .rolling_resistance = rear_ground.rolling_resistance,
      .inertia_ratio = wheel_inertia_ratio },
  };
  const auto travel = travel_limits(params_.longitudinal, direction_);
  const auto result =
    step_wheeled_body(body_, wheels, body_geometry(), terrain_, params_.body, params_.tires, travel, dt);
  state_ = to_pose(body_, terrain_);
  actuators_.acceleration = result.drive;
  net_acceleration_ = result.net_acceleration;
  longitudinal_force_ = result.longitudinal_force;
  imu_ = result.imu;
  axle_contact_modes_ = { .front = result.contact_modes[front], .rear = result.contact_modes[rear] };

  // Anti-windup: a drive that the vehicle cannot act on at top speed does not accumulate. Brakes at rest stay applied:
  // they hold the vehicle where it stands, as far as they can.
  if (sign_of(direction_) * state_.speed >= travel.max_speed and drive_request_ > 0.0) {
    drive_request_ = 0.0;
  }
}

void AckermannPlant::reset(const VehicleState& state)
{
  state_ = state;
  direction_ = moving_direction(state.speed);
  body_ = make_wheeled_body_state(terrain_, state, axle_count);
  actuators_ = {};
  drive_request_ = 0.0;
  applied_drive_ = 0.0;
  net_acceleration_ = 0.0;
  longitudinal_force_ = 0.0;
  imu_ = {};
  axle_contact_modes_ = {};
}

void AckermannPlant::set_terrain(Terrain terrain)
{
  terrain_ = std::move(terrain);
  body_ = make_wheeled_body_state(terrain_, state_, axle_count);
}

void AckermannPlant::displace(double lateral_offset, double yaw_offset)
{
  state_ = displaced(state_, lateral_offset, yaw_offset);
  body_ = make_wheeled_body_state(terrain_, state_, axle_count);
}

auto AckermannPlant::wheel_speed() const -> double
{
  // The steered wheels roll along their heading. Along the body, without slip, they move at the speed of base_link.
  const auto speeds = AxlePair{ .front = axle_wheel_speeds().front * std::cos(actuators_.turn),
    .rear = axle_wheel_speeds().rear };
  switch (params_.drivetrain.driven_axles) {
  case DrivenAxles::front:
    return speeds.front;
  case DrivenAxles::rear:
    return speeds.rear;
  case DrivenAxles::all:
    return 0.5 * (speeds.front + speeds.rear);
  }
  return speeds.rear;
}

auto AckermannPlant::axle_wheel_speeds() const -> AxlePair
{
  return { .front = body_.wheels[front].speed, .rear = body_.wheels[rear].speed };
}

void AckermannPlant::update_steering(double commanded, double dt)
{
  const auto& steering = params_.steering;
  const double target = std::clamp(commanded, -steering.max_steering_angle, steering.max_steering_angle);
  const double rate = std::clamp(first_order_rate(actuators_.turn, target, params_.steering_time_constant, dt),
    -steering.max_steering_rate,
    steering.max_steering_rate);
  actuators_.turn =
    std::clamp(actuators_.turn + rate * dt, -steering.max_steering_angle, steering.max_steering_angle);
}

void AckermannPlant::update_drive_request(double commanded, double dt)
{
  const auto& limits = params_.longitudinal;
  const double target = std::clamp(commanded, -limits.max_deceleration, limits.max_acceleration);
  drive_request_ += first_order_rate(drive_request_, target, params_.acceleration_time_constant, dt) * dt;
}

// The body on the ground under a contact of the vehicle.
auto AckermannPlant::ground_under(const Eigen::Isometry3d& contact) const -> VehicleBody
{
  const Eigen::Vector2d offset = planar(contact);
  const double cos_yaw = std::cos(state_.yaw);
  const double sin_yaw = std::sin(state_.yaw);
  const double x = state_.x + cos_yaw * offset.x() - sin_yaw * offset.y();
  const double y = state_.y + sin_yaw * offset.x() + cos_yaw * offset.y();
  return with_surface(params_.body, surface_.at(x, y));
}

// Engine power limits the drive at speed. The tires apply the grip of the ground. `drive` is along the travel.
auto AckermannPlant::power_limited(double drive) const -> double
{
  const double sign = sign_of(direction_);
  const auto speeds = axle_wheel_speeds();
  const double fastest = std::max({ sign * state_.speed, sign * speeds.front, sign * speeds.rear });
  return std::min(drive, power_limited_drive(params_.body, fastest));
}

// The drivetrain splits the drive. The brake balance splits the braking.
auto AckermannPlant::axle_torques(double drive, const AxleContacts& axles) const -> AxlePair
{
  if (sign_of(direction_) * drive >= 0.0) { return split_drive(params_.drivetrain, drive, axles); }
  return { .front = params_.front_brake_share * drive, .rear = (1.0 - params_.front_brake_share) * drive };
}

auto AckermannPlant::body_geometry() const -> BodyGeometry
{
  return { .center_of_mass = planar(params_.chassis.center_of_mass),
    .yaw_radius_squared = yaw_inertia(params_.chassis) / params_.body.mass,
    .imu = planar(params_.chassis.imu) };
}

}// namespace sim
