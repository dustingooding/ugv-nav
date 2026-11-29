#include "control/ackermann_plant.hpp"

#include <algorithm>
#include <cmath>

#include "control/slip.hpp"
#include "control/terrain_aware_model.hpp"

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
  : params_{ params }, state_{ initial_state }, terrain_{ std::move(terrain) }, surface_{ std::move(surface) }
{}

void AckermannPlant::step(const ControlInput& command, double dt)
{
  const auto body = effective_body();
  update_steering(command.turn, dt);
  update_drive_request(command.acceleration, dt);
  actuators_.acceleration = achievable_drive(body);

  const double previous_speed = state_.speed;
  const double previous_yaw = state_.yaw;
  const TerrainAwareModel<AckermannModel> dynamics{ .kinematics = params_.geometry, .terrain = terrain_, .body = body };
  if (not held_by_brakes(dynamics)) { state_ = control::step(dynamics, state_, actuators_, dt); }
  const double max_speed = params_.longitudinal.max_speed;
  state_.speed = std::clamp(state_.speed, 0.0, max_speed);
  net_acceleration_ = (state_.speed - previous_speed) / dt;

  // Lateral slip: the tyres may not hold the corner or the side slope. Add the
  // slip displacement to the grip-case pose.
  const double yaw_rate = (state_.yaw - previous_yaw) / dt;
  const VehicleState body_pose{ .x = state_.x, .y = state_.y, .yaw = previous_yaw, .speed = state_.speed };
  const auto slip =
    update_lateral_slip(lateral_slip_, body_pose, state_.speed, yaw_rate, actuators_.acceleration, terrain_, body, dt);
  lateral_slip_ = slip.velocity;
  state_.x += slip.displacement_east;
  state_.y += slip.displacement_north;
  imu_ = { .longitudinal_acceleration = net_acceleration_, .lateral_acceleration = slip.acceleration,
    .yaw_rate = yaw_rate,
    .lateral_gravity = lateral_gravity(terrain_, body_pose) };

  // Anti-windup: a demand the vehicle cannot act on (braking at rest, driving
  // at top speed) does not accumulate.
  if ((state_.speed <= 0.0 and drive_request_ < 0.0) or (state_.speed >= max_speed and drive_request_ > 0.0)) {
    drive_request_ = 0.0;
  }
}

void AckermannPlant::reset(const VehicleState& state)
{
  state_ = state;
  actuators_ = {};
  drive_request_ = 0.0;
  net_acceleration_ = 0.0;
  lateral_slip_ = 0.0;
  imu_ = {};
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

// At rest, a drive too weak to overcome the grade leaves the vehicle parked
// rather than rolling it backwards.
auto AckermannPlant::held_by_brakes(const TerrainAwareModel<AckermannModel>& dynamics) const -> bool
{
  return state_.speed <= 0.0 and dynamics.derivative(state_, actuators_)[3] <= 0.0;
}

auto AckermannPlant::effective_body() const -> VehicleBody
{
  return with_surface(params_.body, surface_.at(state_.x, state_.y));
}

auto AckermannPlant::achievable_drive(const VehicleBody& body) const -> double
{
  const auto limits = drive_limits(body, state_.speed, terrain_.slope_along(state_.x, state_.y, state_.yaw));
  return std::clamp(drive_request_, -limits.max_brake, limits.max_drive);
}

}// namespace control
