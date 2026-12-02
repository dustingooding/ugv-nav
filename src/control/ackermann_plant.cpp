#include "control/ackermann_plant.hpp"

#include <algorithm>
#include <cmath>

namespace control {

namespace {
  // Rate at which a first-order lag drives `current` toward `target`; a zero time
  // constant means "reach it now".
  auto first_order_rate(double current, double target, double time_constant, double dt) -> double
  {
    return (target - current) / std::max(time_constant, dt);
  }
}// namespace

AckermannPlant::AckermannPlant(AckermannPlantParams params,
  VehicleState initial_state,
  Terrain terrain,
  SurfaceField surface)
  : params_{ params }, state_{ initial_state }, terrain_{ std::move(terrain) }, surface_{ std::move(surface) },
    contact_{ make_contact_state(terrain_, initial_state) }
{}

void AckermannPlant::step(const ControlInput& command, double dt)
{
  const auto body = effective_body();
  update_steering(command.turn, dt);
  update_drive_request(command.acceleration, dt);

  const double yaw_rate = state_.speed * std::tan(actuators_.turn) / params_.geometry.wheelbase;
  const double max_speed = params_.longitudinal.max_speed;
  applied_drive_ = power_limited(drive_request_, body);
  const auto result = step_contact(contact_,
    { .drive = applied_drive_, .yaw_rate = yaw_rate, .steered = true },
    terrain_,
    body,
    params_.tyres,
    max_speed,
    dt);
  state_ = to_pose(contact_, terrain_);
  actuators_.acceleration = result.drive;
  net_acceleration_ = result.net_acceleration;
  imu_ = result.imu;

  // Anti-windup: a demand the vehicle cannot act on (braking at rest, driving
  // at top speed) does not accumulate.
  if ((state_.speed <= 0.0 and drive_request_ < 0.0) or (state_.speed >= max_speed and drive_request_ > 0.0)) {
    drive_request_ = 0.0;
  }
}

void AckermannPlant::reset(const VehicleState& state)
{
  state_ = state;
  contact_ = make_contact_state(terrain_, state);
  actuators_ = {};
  drive_request_ = 0.0;
  applied_drive_ = 0.0;
  net_acceleration_ = 0.0;
  imu_ = {};
}

void AckermannPlant::set_terrain(Terrain terrain)
{
  terrain_ = std::move(terrain);
  contact_ = make_contact_state(terrain_, state_);
}

void AckermannPlant::displace(double lateral_offset, double yaw_offset)
{
  state_ = displaced(state_, lateral_offset, yaw_offset);
  contact_ = make_contact_state(terrain_, state_);
}

void AckermannPlant::update_steering(double commanded, double dt)
{
  const auto& geometry = params_.geometry;
  const double target = std::clamp(commanded, -geometry.max_steering_angle, geometry.max_steering_angle);
  const double rate = std::clamp(first_order_rate(actuators_.turn, target, params_.steering_time_constant, dt),
    -geometry.max_steering_rate,
    geometry.max_steering_rate);
  actuators_.turn = std::clamp(actuators_.turn + rate * dt, -geometry.max_steering_angle, geometry.max_steering_angle);
}

void AckermannPlant::update_drive_request(double commanded, double dt)
{
  const auto& limits = params_.longitudinal;
  const double target = std::clamp(commanded, -limits.max_deceleration, limits.max_acceleration);
  drive_request_ += first_order_rate(drive_request_, target, params_.acceleration_time_constant, dt) * dt;
}

auto AckermannPlant::effective_body() const -> VehicleBody
{
  return with_surface(params_.body, surface_.at(state_.x, state_.y));
}

// The engine's power caps the drive at speed; the ground's grip is applied by the contact.
auto AckermannPlant::power_limited(double drive, const VehicleBody& body) const -> double
{
  return std::min(drive, power_limited_drive(body, std::max(state_.speed, contact_.wheel_speed)));
}

}// namespace control
