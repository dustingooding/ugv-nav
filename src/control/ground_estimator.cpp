#include "control/ground_estimator.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include "control/travel_frame.hpp"

namespace control {

namespace {
  constexpr int yaw_index = 2;
  constexpr int speed_index = 3;

  auto disturbance_bound(const LongitudinalLimits& limits) -> double
  {
    // A load larger than the full range from drive to brake has no effect on the command.
    return limits.max_acceleration + limits.max_deceleration;
  }

  auto mirrored(GroundEstimatorConfig config) -> GroundEstimatorConfig
  {
    config.longitudinal = control::mirrored(config.longitudinal);
    if (config.axle_grip) { config.axle_grip = control::mirrored(std::move(*config.axle_grip)); }
    if (config.side_grip) { config.side_grip = control::mirrored(std::move(*config.side_grip)); }
    return config;
  }
}// namespace

template<MotionModel Model>
GroundEstimator<Model>::GroundEstimator(Model model, GroundEstimatorConfig config)
  : model_{ std::move(model) }, config_{ std::move(config) },
    disturbance_{ config_.disturbance_time_constant, disturbance_bound(config_.longitudinal) }, grip_{ config_.grip },
    turn_response_{ config_.turn_response }, slip_angles_{ config_.slip_angle }
{}

template<MotionModel Model> void GroundEstimator<Model>::reset()
{
  disturbance_.reset();
  grip_.reset();
  turn_response_.reset();
  slip_angles_.reset();
  disturbance_settled_ = 0.0;
  last_elapsed_ = 0.0;
  last_measured_.reset();
  wheel_speed_history_.reset();
  wheel_speed_.reset();
  last_slip_valid_at_.reset();
}

template<MotionModel Model> void GroundEstimator<Model>::forget_last_cycle()
{
  last_measured_.reset();
  slip_angles_.reset();
  wheel_speed_history_.reset();
  wheel_speed_.reset();
}

template<MotionModel Model> void GroundEstimator<Model>::set_config(const GroundEstimatorConfig& config)
{
  const bool disturbance_changed = config.disturbance_time_constant != config_.disturbance_time_constant
                                   or disturbance_bound(config.longitudinal) != disturbance_bound(config_.longitudinal);
  const bool grip_changed = config.grip != config_.grip;
  const bool turn_response_changed = config.turn_response != config_.turn_response;
  const bool slip_angle_changed = config.slip_angle != config_.slip_angle;
  config_ = direction_ == TravelDirection::reverse ? mirrored(config) : config;
  if (slip_angle_changed) { slip_angles_ = SlipAngleAllowance{ config_.slip_angle }; }
  if (grip_changed) { grip_ = GripEstimator{ config_.grip }; }
  if (turn_response_changed) { turn_response_ = TurnResponseEstimator{ config_.turn_response }; }
  if (disturbance_changed) {
    disturbance_ = LongitudinalDisturbanceEstimator{ config_.disturbance_time_constant,
      disturbance_bound(config_.longitudinal) };
  }
}

template<MotionModel Model> void GroundEstimator<Model>::set_travel_direction(TravelDirection direction)
{
  if (direction == direction_) { return; }
  direction_ = direction;
  config_ = mirrored(std::move(config_));
  forget_last_cycle();
  grip_.forget_slip();
  disturbance_.reset();
  disturbance_settled_ = 0.0;
}

template<MotionModel Model> auto GroundEstimator<Model>::estimate() const -> GroundEstimate
{
  return { .grip = grip_.estimate(),
    .resistance = disturbance_.estimate(),
    .turn_response = turn_response_.estimate(),
    .sliding = grip_.sliding(),
    .readings = { .grip = grip_.reading(), .resistance = resistance_reading() } };
}

template<MotionModel Model>
void GroundEstimator<Model>::update(const ControlCycleInput& input, const ControlInput& previous_command)
{
  const auto measured = within_limits(input.estimate.state, config_.longitudinal);
  const auto command = within_limits(previous_command, config_.longitudinal, model_.turn_limits());
  speed_deviation_ = std::sqrt(input.estimate.speed_variance);
  const auto& slope = input.estimate.slope;
  grade_deviation_ = std::max(config_.grade_tolerance, slope ? slope->deviation_along(measured.yaw) : 0.0);
  align_wheel_speed(input);
  observe_slip_angles(measured, input);
  observe_grip(measured, input, command);
  observe_turn(measured, input);
  observe_load(measured, input, command);
  last_measured_ = measured;
}

// The load that the model does not include: the speed that the model predicted over the last interval, minus the
// measured speed. The prediction starts from the previous measurement and uses the applied drive:
// - a torque drive applies the command. The ground transmits no more drive or braking than its grip, so the prediction
//   uses the command limited to the grip. Thus the estimator does not learn a traction-limited command as a load.
// - a speed drive applies the force that holds its speed, whatever the load. With a drive sensor, the prediction uses
//   the drive that the sensor reads.
template<MotionModel Model>
void GroundEstimator<Model>::observe_load(const VehicleState& measured,
  const ControlCycleInput& input,
  const ControlInput& command)
{
  // While the tires slide, the grip explains the missing drive. The estimator does not learn it as a load.
  if (grip_.sliding()) {
    disturbance_settled_ = 0.0;
    return;
  }
  if (not last_measured_ or input.elapsed <= 0.0) { return; }
  auto applied = command;
  applied.acceleration = config_.speed_driven and input.drive
                           ? input.drive->value
                           : std::clamp(applied.acceleration, -grip_.estimate(), grip_.estimate());
  const auto predicted = step(model_, *last_measured_, applied, input.elapsed);
  disturbance_.update(std::max(0.0, predicted.speed), measured.speed, input.elapsed);
  last_elapsed_ = input.elapsed;
  if (not at_rest(measured)) { disturbance_settled_ += input.elapsed; }
}

// The wheel speed at the time of the estimate, so that the slip compares two speeds of one time. The estimate can be
// older than the wheel speed by the sensing delay of its source. An estimator that learns the scale error of the wheel
// speed corrects it.
template<MotionModel Model> void GroundEstimator<Model>::align_wheel_speed(const ControlCycleInput& input)
{
  if (not input.wheel_speed) {
    wheel_speed_.reset();
    return;
  }
  wheel_speed_history_.add(*input.wheel_speed);
  wheels_aid_ = input.estimate.wheels_aid;
  wheel_speed_ = wheel_speed_history_.at(input.estimate.valid_at);
  wheel_scale_ = input.estimate.wheel_scale;
}

// The road load: the grade of the estimate, the speed noise through the estimator's filter, and the model's own load.
template<MotionModel Model> auto GroundEstimator<Model>::resistance_reading() const -> std::optional<ResistanceReading>
{
  const double time_constant = config_.disturbance_time_constant;
  if (time_constant <= 0.0 or disturbance_settled_ < 3.0 * time_constant or last_elapsed_ <= 0.0) { return std::nullopt; }
  const double grade = standard_gravity * grade_deviation_;
  const double speed =
    std::max(config_.speed_sensing_tolerance, speed_deviation_) / std::sqrt(last_elapsed_ * time_constant);
  return ResistanceReading{ .value = disturbance_.estimate(),
    .tolerance = std::sqrt(grade * grade + speed * speed + config_.resistance_model_tolerance * config_.resistance_model_tolerance) };
}

// The gyro yaw rate against the yaw rate that the measured turn actuator commands (see TurnResponseEstimator).
template<MotionModel Model>
void GroundEstimator<Model>::observe_turn(const VehicleState& measured, const ControlCycleInput& input)
{
  if (not input.imu or not input.turn) { return; }
  const double commanded =
    model_.derivative(measured, { .acceleration = 0.0, .turn = input.turn->value })[yaw_index];
  turn_response_.update(commanded, input.imu->yaw_rate, input.elapsed);
}

template<MotionModel Model>
void GroundEstimator<Model>::observe_slip_angles(const VehicleState& measured, const ControlCycleInput& input)
{
  if (not config_.axle_grip or not input.imu or at_rest(measured)) {
    slip_angles_.reset();
    return;
  }
  slip_angles_.update(*config_.axle_grip, *input.imu, measured.speed, input.elapsed);
}

// Compares the tire force that the cornering demands with the force that the IMU measures.
// - Demanded: speed times the steered yaw rate, minus the pull of the side slope and what a growing slip angle of the
//   rear axle can hold back (see SlipAngleAllowance).
// - A longitudinal shortfall alone is not a slide, because a load or actuator lag can cause it.
// - The wheel-speed sensors and the steering show when the tires are at their grip (see wheels_slipping and
//   understeering).
// - While the tires grip, their slip shows how near the grip the drive is.
// - The drive in the friction circle is the IMU acceleration plus the modeled and learned road load. A torque drive
//   limits it to the commanded drive. A speed drive does not (see GroundEstimatorConfig::speed_driven).
template<MotionModel Model>
void GroundEstimator<Model>::observe_grip(const VehicleState& measured,
  const ControlCycleInput& input,
  const ControlInput& command)
{
  if (not input.imu or input.elapsed <= 0.0) { return; }
  if (at_rest(measured)) {
    // The ground holds the vehicle. The estimator sees no force and no slide, so its caution rises with time.
    grip_.update({ .demanded = {}, .delivered = {}, .at_rest = true }, input.elapsed);
    return;
  }
  const auto& imu = *input.imu;
  const double nominal_rate = model_.derivative(measured, { .acceleration = 0.0, .turn = command.turn })[speed_index];
  const double tire_drive = imu.longitudinal_acceleration - nominal_rate + disturbance_.estimate();
  const double drive = config_.speed_driven
                         ? tire_drive
                         : std::clamp(tire_drive, std::min(0.0, command.acceleration), std::max(0.0, command.acceleration));
  const double steered_yaw_rate = demanded_yaw_rate(measured, input);
  // The tires supply the cornering force minus the force that the side-slope gravity supplies.
  const double turn_force = measured.speed * steered_yaw_rate - imu.lateral_gravity;
  const double lateral_demand = std::copysign(
    std::max(0.0, std::abs(turn_force) - slip_angles_.lateral_acceleration(turn_force)), turn_force);
  // The drive that the tires pass: measured if a sensor is present, else inferred. The part that turns the wheels faster
  // comes off a measured drive.
  auto drive_applied =
    input.drive.value_or(DriveMeasurement{ .value = tire_drive, .tolerance = config_.inferred_drive_tolerance });
  if (input.drive) { drive_applied.value -= config_.wheel_inertia_ratio * imu.longitudinal_acceleration; }
  // The slip that passes the rolling resistance is the same with a linear tire on all ground, and a wheel that rolls free
  // reads the ground speed with it.
  double rolling_slip = 0.0;
  if (config_.rolling_resistance_in_wheels and input.drive and config_.grip.tire_stiffness > 0.0) {
    const double drag = config_.air_drag * measured.speed * std::abs(measured.speed);
    const double tire_force = imu.longitudinal_acceleration - imu.longitudinal_gravity + drag;
    rolling_slip = (drive_applied.value - tire_force) / (imu.normal_gravity * config_.grip.tire_stiffness);
    drive_applied.value = tire_force;
  }
  const auto [demanded, delivered] = grip_forces(measured,
    imu,
    input.drive ? input.drive->sides : std::nullopt,
    { .longitudinal = drive, .lateral = lateral_demand },
    steered_yaw_rate,
    { .longitudinal = drive, .lateral = imu.lateral_acceleration - imu.lateral_gravity });
  // The noise of the shortfall: across, the IMU acceleration, the pull of the side slope, the speed times the gyro and
  // the yaw rate times the speed; along, the IMU acceleration.
  const auto& noise = imu.deviations;
  // The hardest side of a vehicle on sides feels the side slope in another way (see grip_forces), so it is not in its
  // noise.
  const double side_slope_deviation =
    input.estimate.slope and not config_.side_grip ? input.estimate.slope->deviation_across(measured.yaw) : 0.0;
  const double lateral_noise =
    std::hypot(std::hypot(noise.lateral_acceleration, standard_gravity * side_slope_deviation),
      measured.speed * noise.yaw_rate,
      steered_yaw_rate * speed_deviation_);
  const double acceleration_noise = std::max(
    { config_.acceleration_tolerance, noise.longitudinal_acceleration, noise.lateral_acceleration });
  // The command limits a torque drive's reading. The IMU shows the drive without that limit.
  std::optional<PlanarAcceleration> delivered_unlimited;
  if (drive != tire_drive) {
    delivered_unlimited = grip_forces(measured,
      imu,
      input.drive ? input.drive->sides : std::nullopt,
      { .longitudinal = tire_drive, .lateral = lateral_demand },
      steered_yaw_rate,
      { .longitudinal = tire_drive, .lateral = imu.lateral_acceleration - imu.lateral_gravity })
                            .second;
  }
  grip_.update({ .demanded = demanded,
                 .delivered = delivered,
                 .saturated =
                   wheels_slipping(measured) or tires_past_peak(measured, imu, command.acceleration) or understeering(measured, input),
                 .at_rest = stands(measured),
                 .slip = slip_reading(measured, imu, drive_applied.value).transform([&](double wheel_speed) {
                   const double reference_speed = slip_reference_speed(measured.speed, wheel_speed);
                   return TireSlip{ .ratio = (wheel_speed - measured.speed) / reference_speed - rolling_slip,
                     .ratio_tolerance =
                       config_.slip_ratio_tolerance + wheel_scale_bound()
                       + 2.0 * config_.speed_sensing_tolerance / reference_speed,
                     .ratio_deviation = speed_difference_deviation() / reference_speed,
                     .drive = drive_applied.value,
                     .drive_tolerance = drive_applied.tolerance,
                     .normal_gravity = imu.normal_gravity,
                     .repeat = last_slip_valid_at_ and input.estimate.valid_at <= *last_slip_valid_at_ };
                 }),
                 .acceleration_tolerance = std::hypot(acceleration_noise, standard_gravity * grade_deviation_),
                 .shortfall_tolerance = std::max(lateral_noise, noise.longitudinal_acceleration),
                 .delivered_unlimited = delivered_unlimited },
    input.elapsed);
  last_slip_valid_at_ = input.estimate.valid_at;
}

// The demanded and delivered force, as the grip estimator compares them. A vehicle on sides also uses grip for the
// scrub of a turn and for the yaw acceleration of the body, and one side reaches its grip first.
// - With the drive of each side sensed, both forces are as the half of a side patch that works hardest feels them,
//   both on the half and the split of the delivered reading (see hardest_half_forces). The drives and the gyro show the
//   scrub, so the reading assumes no grip.
// - Otherwise both forces are as the side that works hardest feels them (see hardest_side_force), at the grip at
//   which the delivered force puts that side at its grip.
// Both use the measured yaw acceleration: the sides carry it, whatever the command asks.
template<MotionModel Model>
auto GroundEstimator<Model>::grip_forces(const VehicleState& measured,
  const ImuReading& imu,
  const std::optional<SideDrives>& side_drives,
  const PlanarAcceleration& demanded,
  double demanded_yaw_rate,
  const PlanarAcceleration& delivered) const -> std::pair<PlanarAcceleration, PlanarAcceleration>
{
  if (not config_.side_grip) { return { demanded, delivered }; }
  const auto& vehicle = *config_.side_grip;
  const double delivered_yaw_rate = yaw_rate_of_lateral_acceleration(imu);
  if (side_drives) {
    const auto reading = [&](double lateral, double yaw_rate) {
      return SideForceReading{ .drives = *side_drives,
        .longitudinal = imu.longitudinal_acceleration - imu.longitudinal_gravity,
        .lateral = lateral,
        .yaw_rate = yaw_rate,
        .yaw_acceleration = imu.yaw_acceleration,
        .normal_gravity = imu.normal_gravity };
    };
    const auto forces = hardest_half_forces(
      vehicle, reading(demanded.lateral, demanded_yaw_rate), reading(delivered.lateral, delivered_yaw_rate));
    const auto planar = [](const Eigen::Vector2d& felt) {
      return PlanarAcceleration{ .longitudinal = felt.x(), .lateral = felt.y() };
    };
    return { planar(forces.demanded), planar(forces.delivered) };
  }
  const auto motion = [&](double yaw_rate) {
    return TurnMotion{ .speed = measured.speed, .yaw_rate = yaw_rate, .yaw_acceleration = imu.yaw_acceleration };
  };
  const auto felt = [&](double grip, const PlanarAcceleration& force, double yaw_rate) {
    const Eigen::Vector2d hardest =
      hardest_side_force(vehicle, grip, { force.longitudinal, force.lateral }, motion(yaw_rate));
    return PlanarAcceleration{ .longitudinal = hardest.x(), .lateral = hardest.y() };
  };
  const double grip =
    grip_at_side_limit(vehicle, { delivered.longitudinal, delivered.lateral }, motion(delivered_yaw_rate));
  return { felt(grip, demanded, demanded_yaw_rate), felt(grip, delivered, delivered_yaw_rate) };
}

// True when the ground speed and the wheel or side speed are both below the least speed for a slip reading. Wheels
// that spin or lock under a vehicle at rest move faster than that speed, so they do not count as at rest.
template<MotionModel Model>
auto GroundEstimator<Model>::at_rest(const VehicleState& measured) const -> bool
{
  const double wheel_speed = wheel_speed_ ? wheel_speed_->value : measured.speed;
  return std::max(std::abs(measured.speed), std::abs(wheel_speed)) < config_.slip_min_speed;
}

// The wheel speed for the slip reading. There is none:
// - while the vehicle turns faster than the slip reading allows,
// - below the least speed for a slip reading,
// - while the wheels aid the speed of the estimate (see StateEstimate::wheels_aid),
// - while the steered axle, when the wheel speed includes it, corners harder than it drives. A tire that slides sideways
//   does not roll along its heading, so its wheel speed shows a slip that is not there.
template<MotionModel Model>
auto GroundEstimator<Model>::slip_reading(const VehicleState& measured,
  const ImuReading& imu,
  double drive) const -> std::optional<double>
{
  if (std::abs(imu.yaw_rate) > config_.slip_max_yaw_rate or not wheel_speed_ or wheels_aid_) { return std::nullopt; }
  if (std::max(std::abs(measured.speed), std::abs(wheel_speed_->value)) < config_.slip_min_speed) {
    return std::nullopt;
  }
  if (steered_axle_corners_harder(imu, drive)) { return std::nullopt; }
  return wheel_speed_->value;
}

// True when the wheel speed includes the steered (front) axle and that axle passes more force across the body than
// along it: the cornering of the vehicle and the change of its yaw rate against its share of the drive.
template<MotionModel Model>
auto GroundEstimator<Model>::steered_axle_corners_harder(const ImuReading& imu, double drive) const -> bool
{
  if (not config_.axle_grip or config_.axle_grip->drivetrain.driven_axles == DrivenAxles::rear) { return false; }
  const auto front = axle_shares(*config_.axle_grip, drive, grip_.estimate()).front;
  const double across = front.lateral * (imu.lateral_acceleration - imu.lateral_gravity) + front.yaw * imu.yaw_acceleration;
  return std::abs(across) > std::abs(front.longitudinal * drive);
}

// The speed that the slip ratio uses: the faster of the ground speed and the wheel speed, and at least the floor.
template<MotionModel Model>
auto GroundEstimator<Model>::slip_reference_speed(double ground_speed, double wheel_speed) const -> double
{
  return std::max({ std::abs(ground_speed), std::abs(wheel_speed), config_.slip_reference_floor, 1e-9 });
}

// Wheels that spin or lock show that the tires pass all their grip. This overrides the IMU.
template<MotionModel Model>
auto GroundEstimator<Model>::wheels_slipping(const VehicleState& measured) const -> bool
{
  if (not wheel_speed_) { return false; }
  const double slip = std::abs(wheel_speed_->value - measured.speed);
  const double stated_noise = config_.speed_noise_deviations * speed_difference_deviation();
  const double threshold = std::max(config_.wheel_slip_threshold, stated_noise);
  const double ratio_threshold = std::max(config_.wheel_slip_ratio_threshold, wheel_scale_bound());
  return slip > threshold + ratio_threshold * std::abs(measured.speed);
}

template<MotionModel Model> auto GroundEstimator<Model>::stands(const VehicleState& measured) const -> bool
{
  constexpr double slowest_drive{ 0.1 };// [m/s]
  return std::abs(measured.speed) < slowest_drive
         and (not wheel_speed_ or std::abs(wheel_speed_->value) < slowest_drive);
}

// Tires that slip more than at the peak of their curve for the force that they pass (see
// GroundEstimatorConfig::peak_slip_margin). While the wheels give the speed of the estimate, they show no slip. Wheels
// spin or lock only under a drive, so with a light drive a difference of the two speeds is an error of one of them.
template<MotionModel Model>
auto GroundEstimator<Model>::tires_past_peak(const VehicleState& measured,
  const ImuReading& imu,
  double drive) const -> bool
{
  const double stiffness = config_.grip.tire_stiffness;
  if (config_.peak_slip_margin <= 0.0 or stiffness <= 0.0 or not wheel_speed_ or wheels_aid_) { return false; }
  const double wheel_speed = wheel_speed_->value / (1.0 + (wheel_scale_ ? wheel_scale_->error : 0.0));
  const double scale_deviation =
    wheel_scale_ ? std::min(wheel_speed_->scale_deviation, wheel_scale_->deviation) : wheel_speed_->scale_deviation;
  if (std::max(std::abs(measured.speed), std::abs(wheel_speed)) < config_.peak_slip_min_speed) { return false; }
  if (std::abs(drive) < config_.grip.slip_min_drive) { return false; }
  constexpr double peak_over_linear_slip{ 3.0 };// of the brush curve
  const double reference_speed = slip_reference_speed(measured.speed, wheel_speed);
  const double ratio = std::abs(wheel_speed - measured.speed) / reference_speed;
  const double force = std::hypot(imu.longitudinal_acceleration - imu.longitudinal_gravity,
    imu.lateral_acceleration - imu.lateral_gravity);
  const double peak_ratio = peak_over_linear_slip * force / (imu.normal_gravity * stiffness);
  const double stated_error =
    config_.slip_ratio_tolerance
    + config_.speed_noise_deviations * (scale_deviation + speed_difference_deviation() / reference_speed);
  return ratio > config_.peak_slip_margin * peak_ratio + std::max(stated_error, config_.peak_slip_least_margin);
}

// The largest scale error that the wheel speed can have, from the deviation that its reading states.
template<MotionModel Model> auto GroundEstimator<Model>::wheel_scale_bound() const -> double
{
  return wheel_speed_ ? config_.speed_noise_deviations * wheel_speed_->scale_deviation : 0.0;
}

// [m/s] The standard deviation of the difference of the wheel speed and the ground speed that their readings state.
template<MotionModel Model>
auto GroundEstimator<Model>::speed_difference_deviation() const -> double
{
  const double wheel_deviation = wheel_speed_ ? wheel_speed_->standard_deviation : 0.0;
  return std::hypot(wheel_deviation, speed_deviation_);
}

// The yaw rate that the turn actuator demands. In an understeer slide the gyro shows only the turn that the tires
// carry. Thus the sensed steering counts when it surely demands more (see surely_steered_yaw_rate). The steering and
// the gyro are of one time. The demand is compared with the lateral acceleration, which is later by the lag of its
// filter, so the change of the yaw rate over that lag comes off.
template<MotionModel Model>
auto GroundEstimator<Model>::demanded_yaw_rate(const VehicleState& measured, const ControlCycleInput& input) const -> double
{
  const double gyro = input.imu->yaw_rate;
  const double lagged_gyro = yaw_rate_of_lateral_acceleration(*input.imu);
  if (not input.turn) { return lagged_gyro; }
  const double steered = surely_steered_yaw_rate(measured, input);
  return std::abs(steered) > std::abs(gyro) ? steered + (lagged_gyro - gyro) : lagged_gyro;
}

// The least yaw rate that the measured turn surely commands: the commanded yaw rate, reduced by the error of the
// kinematic model, by noise_deviations standard deviations of the turn reading (through the model) and of the gyro, and
// by the turn that the slip angles of the tires can take (see SlipAngleAllowance).
template<MotionModel Model>
auto GroundEstimator<Model>::surely_steered_yaw_rate(const VehicleState& measured, const ControlCycleInput& input) const
  -> double
{
  const auto& turn = *input.turn;
  const auto yaw_rate_for = [&](double value) {
    return model_.derivative(measured, { .acceleration = 0.0, .turn = value })[yaw_index];
  };
  const double steered = yaw_rate_for(turn.value);
  const double deviation = std::hypot(
    std::abs(yaw_rate_for(turn.value + turn.standard_deviation) - steered), input.imu->deviations.yaw_rate);
  const double surely =
    std::max(0.0, (1.0 - config_.steering_model_tolerance) * std::abs(steered) - config_.grip.noise_deviations * deviation
                    - slip_angles_.yaw_rate(steered));
  return steered < 0.0 ? -surely : surely;
}

// True when the steering surely demands a turn and the vehicle turns much less. Then the tires cannot carry the turn,
// also at low speed where the cornering force is small.
template<MotionModel Model>
auto GroundEstimator<Model>::understeering(const VehicleState& measured, const ControlCycleInput& input) const -> bool
{
  if (not input.turn or measured.speed < config_.understeer_min_speed) { return false; }
  const double steered =
    model_.derivative(measured, { .acceleration = 0.0, .turn = input.turn->value })[yaw_index];
  if (std::abs(steered) < config_.understeer_min_yaw_rate) { return false; }
  const double turned = input.imu->yaw_rate * (steered > 0.0 ? 1.0 : -1.0);
  const double surely = std::abs(surely_steered_yaw_rate(measured, input));
  return surely > 0.0 and turned < surely;
}

template class GroundEstimator<AckermannModel>;
template class GroundEstimator<SkidSteerModel>;
template class GroundEstimator<TerrainAwareModel<AckermannModel>>;
template class GroundEstimator<TerrainAwareModel<SkidSteerModel>>;

}// namespace control
