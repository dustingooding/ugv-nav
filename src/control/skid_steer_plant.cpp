#include "control/skid_steer_plant.hpp"

#include <algorithm>
#include <cmath>


namespace control {

namespace {
  // The maximum amount by which the velocity setpoint of the drive can be ahead of the actual speed (anti-windup).
  constexpr double setpoint_lead_limit = 1.0;
}// namespace

SkidSteerPlant::SkidSteerPlant(SkidSteerPlantParams params,
  VehicleState initial_state,
  Terrain terrain,
  SurfaceField surface)
  : params_{ params }, state_{ initial_state }, terrain_{ std::move(terrain) }, surface_{ std::move(surface) },
    contact_{ make_contact_state(terrain_, initial_state) }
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
  contact_ = make_contact_state(terrain_, state);
  applied_drive_ = 0.0;
  imu_ = {};
}

auto SkidSteerPlant::update_speed_setpoint(const VehicleBody& body, double commanded_acceleration, double dt) -> double
{
  const auto& limits = params_.longitudinal;
  const double slope = terrain_.slope_along(state_.x, state_.y, state_.yaw);
  // The track drives run at the commanded speed, within their power. The ground sets how much of that drive it takes.
  const double drive = std::clamp(commanded_acceleration,
    -limits.max_deceleration,
    std::min(limits.max_acceleration, power_limited_drive(body, wheel_speed())));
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

void SkidSteerPlant::set_terrain(Terrain terrain)
{
  terrain_ = std::move(terrain);
  contact_ = make_contact_state(terrain_, state_);
}

void SkidSteerPlant::displace(double lateral_offset, double yaw_offset)
{
  state_ = displaced(state_, lateral_offset, yaw_offset);
  contact_ = make_contact_state(terrain_, state_);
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

  const double yaw_rate = params_.turn_efficiency * (right_track_speed_ - left_track_speed_) / geometry.track_width;

  // The tracks drive the ground toward their mean speed, as far as the grip allows.
  const double track_speed = 0.5 * (left_track_speed_ + right_track_speed_);
  const auto result = step_contact(contact_,
    { .forward_speed = track_speed, .yaw_rate = yaw_rate },
    terrain_,
    body,
    params_.tracks,
    params_.longitudinal.max_speed,
    dt);
  state_ = to_pose(contact_, terrain_);
  actuators_ = { .acceleration = drive, .turn = yaw_rate };
  applied_drive_ = result.drive;
  net_acceleration_ = result.net_acceleration;
  imu_ = result.imu;
}

}// namespace control
