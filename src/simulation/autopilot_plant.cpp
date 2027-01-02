#include "sim/autopilot_plant.hpp"

#include <algorithm>
#include <cmath>

#include "control/angles.hpp"
#include "control/chassis.hpp"
#include "control/vehicle_body.hpp"

namespace sim {

using control::road_load;
using control::standard_gravity;
using control::wheelbase;
using control::wrap_angle;

namespace {
  constexpr double timing_tolerance{ 1e-9 };// [s]
  constexpr double steering_speed_min{ 1.0 };// [m/s] AR_ATTCONTROL_STEER_SPEED_MIN
  constexpr double turn_rate_floor{ std::numbers::pi / 180.0 };// [rad/s] the turn limit never goes below 1 deg/s
  // The steering loop has its crossover at half the steering bandwidth at this fraction of the cruise speed. Below that
  // speed the yaw rate answers the steering less, and the loop is slower in proportion.
  constexpr double steering_design_fraction{ 0.5 };

  // A PI loop on a plant with gain `gain` (output per unit of loop output) behind a first-order lag `lag`: the zero
  // of the PI cancels the lag, and the crossover is at half the bandwidth of the lag. The steering gives a yaw rate
  // in proportion to it.
  auto lag_cancelling_gains(AutopilotLoopGains gains, double gain, double lag) -> AutopilotLoopGains
  {
    const double crossover = 1.0 / (2.0 * lag);
    gains.i = crossover / gain;
    gains.p = gains.i * lag;
    return gains;
  }

  // A PI loop on an integrating plant (output rate per unit of loop output `gain`) behind a first-order lag `lag`:
  // the P term puts the crossover at half the bandwidth of the lag, and the I term, with its zero at a quarter of the
  // crossover, removes the error of a steady load. The throttle gives an acceleration, and the speed is its integral.
  auto integrating_plant_gains(AutopilotLoopGains gains, double gain, double lag) -> AutopilotLoopGains
  {
    const double crossover = 1.0 / (2.0 * lag);
    gains.p = crossover / gain;
    gains.i = gains.p * crossover / 4.0;
    return gains;
  }
}// namespace

auto tuned_autopilot(const AckermannPlantParams& plant, double cruise_speed) -> AutopilotParams
{
  AutopilotParams params;
  params.cruise_speed = cruise_speed;
  params.cruise_throttle = road_load(plant.body, cruise_speed, 0.0) / plant.longitudinal.max_acceleration;
  params.steering.ff = wheelbase(plant.axles) / (cruise_speed * plant.steering.max_steering_angle);
  params.acceleration_max = plant.longitudinal.max_acceleration;
  params.deceleration_max = plant.longitudinal.max_deceleration;
  params.speed =
    integrating_plant_gains(params.speed, plant.longitudinal.max_acceleration, plant.acceleration_time_constant);
  const double design_speed = steering_design_fraction * cruise_speed;
  const double yaw_rate_per_steering = design_speed * plant.steering.max_steering_angle / wheelbase(plant.axles);
  params.steering = lag_cancelling_gains(params.steering, yaw_rate_per_steering, plant.steering_time_constant);
  return params;
}

auto AutopilotLoop::update(double target, double measured, double dt, bool output_limited) -> double
{
  const double error = target - measured;
  const double alpha = dt / (dt + 1.0 / (2.0 * std::numbers::pi * gains_.error_filter));
  filtered_error_ = filtered_error_ ? *filtered_error_ + alpha * (error - *filtered_error_) : error;
  const double increment = gains_.i * *filtered_error_ * dt;
  const bool grows = increment * integral_ > 0.0 or integral_ == 0.0;
  if (not(output_limited and grows)) { integral_ = std::clamp(integral_ + increment, -gains_.imax, gains_.imax); }
  return gains_.p * *filtered_error_ + integral_ + gains_.ff * target;
}

void AutopilotLoop::reset()
{
  filtered_error_.reset();
  integral_ = 0.0;
}

Autopilot::Autopilot(const AutopilotParams& params)
  : params_{ params }, speed_loop_{ params.speed }, steering_loop_{ params.steering }
{}

void Autopilot::set_params(const AutopilotParams& params)
{
  params_ = params;
  speed_loop_.set_gains(params.speed);
  steering_loop_.set_gains(params.steering);
}

auto Autopilot::step(const GuidedCommand& received, const VehicleState& state, const ActuatorLimits& limits, double dt)
  -> DriveCommand
{
  const auto command = target_timed_out() ? GuidedCommand{} : received;
  if (not time_since_loops_) {
    run_loops(command, state, params_.loop_period);
    time_since_loops_ = 0.0;
  } else if (*time_since_loops_ >= params_.loop_period - timing_tolerance) {
    run_loops(command, state, *time_since_loops_);
    time_since_loops_ = 0.0;
  }
  *time_since_loops_ += dt;
  if (time_since_target_) { *time_since_target_ += dt; }
  update_gear(state.speed);
  const double along_travel = sign_of(gear_) * throttle_;
  const double full = along_travel >= 0.0 ? limits.longitudinal.max_acceleration : limits.longitudinal.max_deceleration;
  return { .acceleration = along_travel * full,
    .turn = steering_ * limits.steering.max_steering_angle,
    .direction = gear_ };
}

void Autopilot::reset(const VehicleState& state)
{
  speed_loop_.reset();
  steering_loop_.reset();
  desired_speed_.reset();
  desired_turn_rate_.reset();
  time_since_loops_.reset();
  time_since_target_.reset();
  yaw_at_loops_ = state.yaw;
  measured_turn_rate_ = 0.0;
  throttle_ = 0.0;
  steering_output_ = 0.0;
  steering_ = 0.0;
  stopped_ = false;
  gear_ = moving_direction(state.speed);
  motor_controller_ = BrakeFirst::drove_forward;
}

void Autopilot::run_loops(const GuidedCommand& command, const VehicleState& state, double dt)
{
  if (time_since_loops_) { measured_turn_rate_ = wrap_angle(state.yaw - yaw_at_loops_) / dt; }
  yaw_at_loops_ = state.yaw;
  update_throttle(command.speed, state.speed, dt);
  update_steering(command.yaw_rate, state.speed, dt);
}

void Autopilot::update_throttle(double commanded_speed, double speed, double dt)
{
  const double previous = desired_speed_.value_or(speed);
  if (params_.cruise_speed > 0.0) {
    commanded_speed = std::clamp(commanded_speed, -params_.cruise_speed, params_.cruise_speed);
  }
  double desired = commanded_speed;
  if (params_.acceleration_max > 0.0) {
    const bool slowing = std::abs(commanded_speed) < std::abs(previous) and params_.deceleration_max > 0.0;
    const double change_max = (slowing ? params_.deceleration_max : params_.acceleration_max) * dt;
    desired = std::clamp(commanded_speed, previous - change_max, previous + change_max);
  }
  desired_speed_ = desired;

  const bool stands = desired == 0.0 and (stopped_ or std::abs(speed) <= params_.stop_speed);
  stopped_ = params_.stop_speed > 0.0 and commanded_speed == 0.0 and stands;
  if (stopped_) {
    speed_loop_.reset();
    throttle_ = 0.0;
    return;
  }

  const bool cruise_known = params_.cruise_speed > 0.0 and params_.cruise_throttle > 0.0;
  const double throttle_base = cruise_known ? desired * params_.cruise_throttle / params_.cruise_speed : 0.0;
  const bool limited = std::abs(throttle_) >= 1.0;
  throttle_ = std::clamp(speed_loop_.update(desired, speed, dt, limited) + throttle_base, -1.0, 1.0);
}

void Autopilot::update_steering(double commanded_turn_rate, double speed, double dt)
{
  const double previous = desired_turn_rate_.value_or(measured_turn_rate_);
  double desired = commanded_turn_rate;
  if (params_.turn_acceleration_max > 0.0) {
    const double change_max = params_.turn_acceleration_max * dt;
    desired = std::clamp(desired, previous - change_max, previous + change_max);
  }
  if (params_.turn_rate_max > 0.0) { desired = std::clamp(desired, -params_.turn_rate_max, params_.turn_rate_max); }
  const double lateral_limit = std::max(params_.turn_max_g, 0.1) * standard_gravity;
  const double steering_speed = std::max(std::abs(speed), steering_speed_min);
  const double turn_limit = std::max(lateral_limit / steering_speed, turn_rate_floor);
  desired = std::clamp(desired, -turn_limit, turn_limit);
  desired_turn_rate_ = desired;

  const bool limited = std::abs(steering_output_) >= 1.0;
  steering_output_ = std::clamp(steering_loop_.update(desired, measured_turn_rate_, dt, limited), -1.0, 1.0);
  const bool backs_up = gear_ == TravelDirection::reverse and speed < 0.0;
  steering_ = backs_up ? -steering_output_ : steering_output_;
}

void Autopilot::update_gear(double speed)
{
  if (params_.brakes_before_reverse) { update_motor_controller(); }
  gear_ = gear_after_request(gear_, wanted_gear(), speed);
}

// The gear of the speed target. With no speed as the target, the gear stays.
auto Autopilot::wanted_gear() const -> TravelDirection
{
  const double desired = desired_speed_.value_or(0.0);
  if (desired == 0.0) { return gear_; }
  const bool can_reverse = not params_.brakes_before_reverse or motor_controller_ == BrakeFirst::reverses;
  return desired < 0.0 and can_reverse ? TravelDirection::reverse : TravelDirection::forward;
}

void Autopilot::update_motor_controller()
{
  constexpr double neutral{ 0.02 };// of the full throttle
  if (gear_ == TravelDirection::reverse) { return; }
  if (throttle_ > neutral) {
    motor_controller_ = BrakeFirst::drove_forward;
  } else if (throttle_ < -neutral) {
    if (motor_controller_ == BrakeFirst::drove_forward) { motor_controller_ = BrakeFirst::braked; }
  } else if (motor_controller_ == BrakeFirst::braked) {
    motor_controller_ = BrakeFirst::reverses;
  }
}

}// namespace sim
