#include "sim/skid_steer_plant.hpp"

#include <algorithm>
#include <cmath>
#include <span>

#include "sim/surface_contact.hpp"

namespace sim {

using control::power_limited_drive;
using control::standard_gravity;
using control::SurfaceField;
using control::Terrain;
using control::track_width;
using control::SideDriveCommand;
using control::SideLoads;
using control::VehicleBody;
using control::VehicleState;
using control::yaw_inertia;

namespace {
  constexpr std::size_t contact_count = 4;
  constexpr std::size_t left_front = 0;
  constexpr std::size_t left_rear = 1;
  constexpr std::size_t right_front = 2;
  constexpr std::size_t right_rear = 3;

  auto planar(const Eigen::Isometry3d& pose) -> Eigen::Vector2d { return pose.translation().head<2>(); }

  // The fraction of its grip that one contact uses.
  auto contact_grip_used(const WheelInput& input, const TireForce& force, ContactMode mode) -> double
  {
    if (mode != ContactMode::grips) { return 1.0; }
    const double grip = input.traction_coefficient * input.load;
    return grip > 0.0 ? std::hypot(force.drive, force.lateral) / grip : 0.0;
  }

  auto grip_used(std::span<const WheelInput> inputs, const WheeledBodyStep& result) -> SideGripUse
  {
    const auto used = [&](std::size_t index) {
      return contact_grip_used(inputs[index], result.tire_forces[index], result.contact_modes[index]);
    };
    return { .left = std::max(used(left_front), used(left_rear)), .right = std::max(used(right_front), used(right_rear)) };
  }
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
  direction_ = moving_direction(state.speed);
  left_side_speed_ = state.speed;
  right_side_speed_ = state.speed;
  body_ = make_wheeled_body_state(terrain_, state, contact_count);
  applied_drive_ = 0.0;
  applied_side_drives_ = {};
  side_grip_used_ = {};
  left_side_power_ = 0.0;
  right_side_power_ = 0.0;
  ground_force_ = Eigen::Vector2d::Zero();
  side_loads_ = {};
  imu_ = {};
}

void SkidSteerPlant::update_speed_setpoint(const SideDriveCommand& command, double dt)
{
  const double ramp = std::abs(command.acceleration) * dt;
  const double target = std::max(command.speed, -params_.longitudinal.max_reverse_speed);
  const double gap = target - speed_setpoint_;
  speed_setpoint_ = ramp > 0.0 ? speed_setpoint_ + std::clamp(gap, -ramp, ramp) : target;
  if (speed_setpoint_ != 0.0) {
    direction_ = gear_after_request(direction_, moving_direction(speed_setpoint_), state_.speed);
  }
}

// Each contact of a side gets the share of its motor's limits that its load gives it. The force that drives the side
// along its motion has a power limit: at least half of the power, and all of the power that the other motor did not
// use in the last step. The force that brakes it has only the force limit.
auto SkidSteerPlant::motor_limits(double side_speed, double load_share, double other_power) const -> MotorLimits
{
  const double force = params_.max_side_force;
  const double total_power = params_.body.max_drive_power / params_.body.mass;
  const double available = std::clamp(1.0 - other_power / total_power, 0.5, 2.0);
  const double powered = std::min(force, available * power_limited_drive(params_.body, std::abs(side_speed)));
  const bool forward = side_speed >= 0.0;
  return { .forward = load_share * (forward ? powered : force), .backward = load_share * (forward ? force : powered) };
}

auto SkidSteerPlant::side_toward(double current, double target, double dt) const -> double
{
  const double rate = std::clamp((target - current) / std::max(params_.side_time_constant, dt),
    -params_.max_side_acceleration,
    params_.max_side_acceleration);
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

void SkidSteerPlant::step(const SideDriveCommand& command, double dt)
{
  const auto& limits = params_.limits;
  const double width = params_.track_width_multiplier * track_width(params_.sides);
  update_speed_setpoint(command, dt);

  const double yaw_rate_command = std::clamp(command.yaw_rate, -limits.max_yaw_rate, limits.max_yaw_rate);
  const double half_differential = yaw_rate_command * width / 2.0;
  const auto saturate = [&](double speed) { return std::clamp(speed, -limits.max_side_speed, limits.max_side_speed); };
  left_side_speed_ = side_toward(left_side_speed_, saturate(speed_setpoint_ - half_differential), dt);
  right_side_speed_ = side_toward(right_side_speed_, saturate(speed_setpoint_ + half_differential), dt);

  const auto frame = contact_frame(terrain_, state_.x, state_.y, state_.yaw);
  const double normal_gravity = standard_gravity * frame.normal.z();
  side_loads_ = control::side_loads(params_.chassis, params_.sides, normal_gravity, ground_force_);
  const auto inputs = contacts(side_loads_);
  const auto result = step_wheeled_body(body_,
    inputs,
    body_geometry(),
    terrain_,
    params_.body,
    params_.traction,
    travel_limits(params_.longitudinal, direction_),
    dt);
  state_ = to_pose(body_, terrain_);
  // A side whose motor is at its limit runs slower than its target.
  left_side_speed_ = 0.5 * (body_.wheels[left_front].speed + body_.wheels[left_rear].speed);
  right_side_speed_ = 0.5 * (body_.wheels[right_front].speed + body_.wheels[right_rear].speed);
  actuators_ = { .acceleration = result.drive, .turn = (right_side_speed_ - left_side_speed_) / width };
  applied_drive_ = result.drive;
  const auto& tires = result.tire_forces;
  applied_side_drives_ = { .left = tires[left_front].drive + tires[left_rear].drive,
    .right = tires[right_front].drive + tires[right_rear].drive };
  left_side_power_ = applied_side_drives_.left * left_side_speed_;
  right_side_power_ = applied_side_drives_.right * right_side_speed_;
  side_grip_used_ = grip_used(inputs, result);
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

// Each half of a side patch meets the ground at its middle, a quarter of the patch length from the middle of the patch.
auto SkidSteerPlant::contacts(const SideLoads& loads) const -> std::array<WheelInput, 4>
{
  const Eigen::Vector2d quarter{ 0.25 * params_.sides.contact_length, 0.0 };
  const auto contact = [&](const Eigen::Vector2d& position,
                         double load,
                         double side_load,
                         double side_speed,
                         double other_power) {
    const auto ground = ground_under(position);
    const double share = side_load > 0.0 ? load / side_load : 0.5;
    return WheelInput{ .position = position,
      .load = load,
      .traction_coefficient = ground.traction_coefficient,
      .rolling_resistance = ground.rolling_resistance,
      .held_speed = side_speed,
      .motor = motor_limits(side_speed, share, other_power) };
  };
  const double left_load = loads.left.front + loads.left.rear;
  const double right_load = loads.right.front + loads.right.rear;
  const Eigen::Vector2d left = planar(params_.sides.left);
  const Eigen::Vector2d right = planar(params_.sides.right);
  std::array<WheelInput, contact_count> inputs;
  inputs[left_front] = contact(left + quarter, loads.left.front, left_load, left_side_speed_, right_side_power_);
  inputs[left_rear] = contact(left - quarter, loads.left.rear, left_load, left_side_speed_, right_side_power_);
  inputs[right_front] = contact(right + quarter, loads.right.front, right_load, right_side_speed_, left_side_power_);
  inputs[right_rear] = contact(right - quarter, loads.right.rear, right_load, right_side_speed_, left_side_power_);
  return inputs;
}

auto SkidSteerPlant::body_geometry() const -> BodyGeometry
{
  return { .center_of_mass = planar(params_.chassis.center_of_mass),
    .yaw_radius_squared = yaw_inertia(params_.chassis) / params_.body.mass,
    .imu = planar(params_.chassis.imu) };
}

}// namespace sim
