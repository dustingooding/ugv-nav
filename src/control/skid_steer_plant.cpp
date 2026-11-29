#include "control/skid_steer_plant.hpp"

#include <algorithm>
#include <cmath>

#include "control/slip.hpp"

namespace control {

namespace {
  // How far the drive's velocity setpoint may run ahead of the actual speed
  // (anti-windup).
  constexpr double setpoint_lead_limit = 1.0;
}// namespace

SkidSteerPlant::SkidSteerPlant(SkidSteerPlantParams params,
  VehicleState initial_state,
  Terrain terrain,
  SurfaceField surface)
  : params_{ params }, state_{ initial_state }, terrain_{ std::move(terrain) }, surface_{ std::move(surface) }
{
  reset(initial_state);
}

void SkidSteerPlant::reset(const VehicleState& state)
{
  state_ = state;
  actuators_ = {};
  net_acceleration_ = 0.0;
  speed_setpoint_ = state.speed;
  left_track_speed_ = state.speed;
  right_track_speed_ = state.speed;
  lateral_slip_ = 0.0;
  imu_ = {};
}

auto SkidSteerPlant::update_speed_setpoint(const VehicleBody& body, double commanded_acceleration, double dt) -> double
{
  const auto& limits = params_.longitudinal;
  const double slope = terrain_.slope_along(state_.x, state_.y, state_.yaw);
  const auto ground = drive_limits(body, state_.speed, slope);
  const double drive = std::clamp(commanded_acceleration,
    -std::min(limits.max_deceleration, ground.max_brake),
    std::min(limits.max_acceleration, ground.max_drive));
  const double net = drive - road_load(body, state_.speed, slope);
  speed_setpoint_ = std::clamp(speed_setpoint_ + net * dt,
    std::max(0.0, state_.speed - setpoint_lead_limit),
    std::min(limits.max_speed, state_.speed + setpoint_lead_limit));
  return drive;
}

auto SkidSteerPlant::track_toward(double current, double target, double dt) const -> double
{
  const double rate = std::clamp((target - current) / std::max(params_.track_time_constant, dt),
    -params_.max_track_acceleration,
    params_.max_track_acceleration);
  return current + rate * dt;
}

void SkidSteerPlant::step(const ControlInput& command, double dt)
{
  const auto& geometry = params_.geometry;
  const auto body = with_surface(params_.body, surface_.at(state_.x, state_.y));
  const double drive = update_speed_setpoint(body, command.acceleration, dt);

  const double yaw_rate_command = std::clamp(command.turn, -geometry.max_yaw_rate, geometry.max_yaw_rate);
  const double half_differential = yaw_rate_command * geometry.track_width / 2.0;
  const auto saturate = [&](double speed) {
    return std::clamp(speed, -geometry.max_track_speed, geometry.max_track_speed);
  };
  left_track_speed_ = track_toward(left_track_speed_, saturate(speed_setpoint_ - half_differential), dt);
  right_track_speed_ = track_toward(right_track_speed_, saturate(speed_setpoint_ + half_differential), dt);

  const double previous_speed = state_.speed;
  const double speed = 0.5 * (left_track_speed_ + right_track_speed_);
  const double yaw_rate = params_.turn_efficiency * (right_track_speed_ - left_track_speed_) / geometry.track_width;

  // Speed comes from the tracks: move along the surface at constant speed,
  // projected onto the map plane.
  const double slope = terrain_.slope_along(state_.x, state_.y, state_.yaw);
  const double horizontal_fraction = 1.0 / std::sqrt(1.0 + slope * slope);
  VehicleState moving = state_;
  moving.speed = speed;
  const double previous_yaw = state_.yaw;
  const auto next = control::step(geometry, moving, { .acceleration = 0.0, .turn = yaw_rate }, dt);
  state_ = { .x = state_.x + horizontal_fraction * (next.x - state_.x),
    .y = state_.y + horizontal_fraction * (next.y - state_.y),
    .yaw = next.yaw,
    .speed = speed };

  // Lateral slip from a side slope exceeding grip. Tracked drive is
  // longitudinal, so tractive_accel is the drive.
  const VehicleState body_pose{ .x = state_.x, .y = state_.y, .yaw = previous_yaw, .speed = speed };
  const auto slip = update_lateral_slip(lateral_slip_, body_pose, speed, yaw_rate, drive, terrain_, body, dt);
  lateral_slip_ = slip.velocity;
  state_.x += slip.displacement_east;
  state_.y += slip.displacement_north;

  actuators_ = { .acceleration = drive, .turn = yaw_rate };
  net_acceleration_ = (speed - previous_speed) / dt;
  imu_ = { .longitudinal_acceleration = net_acceleration_, .lateral_acceleration = slip.acceleration,
    .yaw_rate = yaw_rate,
    .lateral_gravity = lateral_gravity(terrain_, body_pose) };
}

}// namespace control
