#include "control/skid_steer_plant.hpp"

#include <algorithm>
#include <cmath>

#include "control/surface_contact.hpp"

namespace control {

namespace {
  // The maximum amount by which the velocity setpoint of the drive can be ahead of the actual speed (anti-windup).
  constexpr double setpoint_lead_limit = 1.0;

  constexpr std::size_t contact_count = 4;
  constexpr std::size_t left_front = 0;
  constexpr std::size_t left_rear = 1;
  constexpr std::size_t right_front = 2;
  constexpr std::size_t right_rear = 3;

  auto planar(const Eigen::Isometry3d& pose) -> Eigen::Vector2d { return pose.translation().head<2>(); }
}// namespace

SkidSteerPlant::SkidSteerPlant(SkidSteerPlantParams params,
  VehicleState initial_state,
  Terrain terrain,
  SurfaceField surface)
  : params_{ params }, state_{ initial_state }, terrain_{ std::move(terrain) }, surface_{ std::move(surface) },
    body_{ make_wheeled_body_state(terrain_, initial_state, contact_count) }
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
  body_ = make_wheeled_body_state(terrain_, state, contact_count);
  applied_drive_ = 0.0;
  ground_force_ = Eigen::Vector2d::Zero();
  track_loads_ = {};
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
  body_ = make_wheeled_body_state(terrain_, state_, contact_count);
}

void SkidSteerPlant::displace(double lateral_offset, double yaw_offset)
{
  state_ = displaced(state_, lateral_offset, yaw_offset);
  body_ = make_wheeled_body_state(terrain_, state_, contact_count);
}

void SkidSteerPlant::step(const ControlInput& command, double dt)
{
  const auto& limits = params_.limits;
  const double width = params_.track_width_multiplier * track_width(params_.tracks);
  const auto body = ground_under(Eigen::Vector2d::Zero());
  const double drive = update_speed_setpoint(body, command.acceleration, dt);

  const double yaw_rate_command = std::clamp(command.turn, -limits.max_yaw_rate, limits.max_yaw_rate);
  const double half_differential = yaw_rate_command * width / 2.0;
  const auto saturate = [&](double speed) { return std::clamp(speed, -limits.max_track_speed, limits.max_track_speed); };
  left_track_speed_ = track_toward(left_track_speed_, saturate(speed_setpoint_ - half_differential), dt);
  right_track_speed_ = track_toward(right_track_speed_, saturate(speed_setpoint_ + half_differential), dt);

  const auto frame = contact_frame(terrain_, state_.x, state_.y, state_.yaw);
  const double normal_gravity = standard_gravity * frame.normal.z();
  track_loads_ = control::track_loads(params_.chassis, params_.tracks, normal_gravity, ground_force_);
  const auto result = step_wheeled_body(body_,
    contacts(track_loads_),
    body_geometry(),
    terrain_,
    params_.body,
    params_.traction,
    params_.longitudinal.max_speed,
    dt);
  state_ = to_pose(body_, terrain_);
  actuators_ = { .acceleration = drive, .turn = (right_track_speed_ - left_track_speed_) / width };
  applied_drive_ = result.drive;
  net_acceleration_ = result.net_acceleration;
  ground_force_ = { result.longitudinal_force, result.lateral_force };
  imu_ = result.imu;
}

auto SkidSteerPlant::ground_under(const Eigen::Vector2d& offset) const -> VehicleBody
{
  const double cos_yaw = std::cos(state_.yaw);
  const double sin_yaw = std::sin(state_.yaw);
  const double x = state_.x + cos_yaw * offset.x() - sin_yaw * offset.y();
  const double y = state_.y + sin_yaw * offset.x() + cos_yaw * offset.y();
  return with_surface(params_.body, surface_.at(x, y));
}

// Each half of a track patch meets the ground at its middle, a quarter of the patch length from the middle of the patch.
auto SkidSteerPlant::contacts(const TrackLoads& loads) const -> std::array<WheelInput, 4>
{
  const Eigen::Vector2d quarter{ 0.25 * params_.tracks.contact_length, 0.0 };
  const auto contact = [&](const Eigen::Vector2d& position, double load, double track_speed) {
    const auto ground = ground_under(position);
    return WheelInput{ .position = position,
      .load = load,
      .traction_coefficient = ground.traction_coefficient,
      .rolling_resistance = ground.rolling_resistance,
      .track_speed = track_speed };
  };
  const Eigen::Vector2d left = planar(params_.tracks.left);
  const Eigen::Vector2d right = planar(params_.tracks.right);
  std::array<WheelInput, contact_count> inputs;
  inputs[left_front] = contact(left + quarter, loads.left.front, left_track_speed_);
  inputs[left_rear] = contact(left - quarter, loads.left.rear, left_track_speed_);
  inputs[right_front] = contact(right + quarter, loads.right.front, right_track_speed_);
  inputs[right_rear] = contact(right - quarter, loads.right.rear, right_track_speed_);
  return inputs;
}

auto SkidSteerPlant::body_geometry() const -> BodyGeometry
{
  return { .center_of_mass = planar(params_.chassis.center_of_mass),
    .yaw_radius_squared = yaw_inertia(params_.chassis) / params_.body.mass,
    .imu = planar(params_.chassis.imu) };
}

}// namespace control
