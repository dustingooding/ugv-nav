#pragma once

#include <algorithm>
#include <cmath>
#include <concepts>
#include <cstdint>
#include <deque>
#include <functional>
#include <initializer_list>
#include <limits>
#include <memory>
#include <optional>
#include <random>
#include <stdexcept>
#include <utility>
#include <vector>

#include "control/angles.hpp"
#include "control/drive_interface.hpp"
#include "control/guidance_runner.hpp"
#include "control/imu_mount.hpp"
#include "control/latest_value_adapter.hpp"
#include "control/raw_imu.hpp"
#include "control/reference.hpp"
#include "control/sensor_spec.hpp"
#include "control/state_estimate.hpp"
#include "control/tracking_controller.hpp"
#include "control/waypoint_mission.hpp"
#include "control/wheel_speed_motion.hpp"
#include "sim/body_attitude.hpp"
#include "sim/gnss_receiver.hpp"
#include "sim/imu_unit.hpp"
#include "sim/scalar_sensor.hpp"
#include "sim/surface_contact.hpp"
#include "sim/ground_truth_slope.hpp"
#include "sim/mavlink_guided_link.hpp"
#include "sim/vehicle_plant.hpp"

namespace sim {

using control::ControllerOutput;
using control::ControlRequest;
using control::DirectDrive;
using control::DriveInterface;
using control::DriveMeasurement;
using control::GuidanceMode;
using control::GuidanceParams;
using control::GuidanceRunner;
using control::HeadingSpeedCommand;
using control::ImpasseReport;
using control::base_link_deviations;
using control::ImuReading;
using control::MountedImuReading;
using control::PathClosure;
using control::Reading;
using control::ReferenceTrajectory;
using control::SpeedProfileParams;
using control::SideDrives;
using control::StateEstimate;
using control::TrackingController;
using control::Waypoint;
using control::WaypointMission;
using control::wrap_angle;
using control::YawAccelerationFilter;

struct MeasurementNoise
{
  double position{ 0.0 };
  double yaw{ 0.0 };
  double speed{ 0.0 };
  double acceleration{ 0.0 };// IMU acceleration [m/s²]
  double yaw_rate{ 0.0 };// gyro [rad/s]
  double wheel_speed{ 0.0 };// wheel-speed sensors or side encoders [m/s]
  double drive{ 0.0 };// drive torque sensors, as force per unit mass [m/s²]
};

struct SimulationConfig
{
  // [s] The longest physics step. The simulation uses the longest step that is not longer than this and that divides
  // the control period into whole steps (see physics_step_for).
  double max_physics_dt{ 0.01 };
  double control_period{ 0.05 };
  // [s] The age of the measurement when the controller reads it: the sensors, their filters and the transport to the
  // controller. The controller is not told about it.
  double sensing_delay{ 0.0 };
  // [s] The time from the command to the plant that applies it: the compute after the read and the transport to the
  // drive. The controller is not told about it.
  double actuation_delay{ 0.0 };
  SpeedProfileParams speed_profile{};
  GuidanceParams guidance{};
  MeasurementNoise noise{};
  // [m/s²] The tolerance that the drive torque sensors state for their reading. Empty when the vehicle has no such
  // sensor.
  std::optional<double> drive_sensor_tolerance{ 0.05 };
  std::uint32_t seed{ 7 };
  // The measurement path's own copy of the IMU mount pose in base_link. It takes the IMU reading to base_link.
  Eigen::Isometry3d imu_mount{ Eigen::Isometry3d::Identity() };
  // [s] Filter of the gyro derivative (see YawAccelerationFilter). The filter runs at the IMU rate, every physics step.
  double yaw_acceleration_time_constant{ 0.03 };
  // The sensors of the vehicle. With ground_truth, the truth provider gives the estimate. Otherwise, in direct drive:
  // - the latest-value adapter gives the position and the speed from the GNSS receiver, with the heading of the
  //   compass (or the measured yaw without one);
  // - the wheel speed is the motor speed (see motor_wheel_speed), and the turn is the steering sensor's reading, or
  //   none without one;
  // - an IMU at a mount reads raw, and the raw IMU adapter removes gravity with its tilt filter, which the wheel speed
  //   corrects (see control::WheelSpeedMotion).
  // Over MAVLink, the autopilot's solution is the estimate.
  control::SensorSet sensors{};
  // The measurement path's own copy of the GNSS antenna pose in base_link.
  Eigen::Isometry3d gnss_antenna{ Eigen::Isometry3d::Identity() };
  // How the body pitches and rolls on its suspension, as the raw IMU reads it.
  control::SuspensionResponse suspension{};
  // [s] The tilt filter of the raw IMU adapter (see control::TiltFilter).
  double tilt_time_constant{ 3.0 };
  // [m/s²] The full drive of the plant, against which the compass's drive coupling scales.
  double full_drive{ 2.5 };
  // When the wheel speed gives the motion for the tilt filter.
  control::WheelSpeedMotionSettings wheel_motion{ .derivative_time_constant = 0.1,
    .slip_threshold = 0.3,
    .slip_ratio_threshold = 0.1,
    .noise_deviations = 3.0,
    .max_age = 0.25 };
};

// The standard deviation of each component of the ground slope that the companion reads from the autopilot's attitude.
// It is a declared value: the autopilot's own variances are not read.
inline constexpr double autopilot_slope_deviation{ 0.01 };

// [s] The shortest physics step that physics_step_for gives.
inline constexpr double min_physics_dt{ 1e-4 };

// [s] The longest physics step that is not longer than max_physics_dt and that divides the control period and each
// delay into whole steps. Throws std::invalid_argument when the control period or max_physics_dt is not positive, when
// a delay is negative, or when no step of at least min_physics_dt divides them.
[[nodiscard]] inline auto physics_step_for(double control_period,
  double max_physics_dt,
  std::initializer_list<double> delays = {}) -> double
{
  const bool delays_valid = std::ranges::all_of(delays, [](double delay) { return delay >= 0.0; });
  if (not(control_period > 0.0) or not(max_physics_dt > 0.0) or not delays_valid) {
    throw std::invalid_argument(
      "the control period and the longest physics step must be positive, and a delay must not be negative");
  }
  constexpr double ratio_tolerance{ 1e-9 };
  const auto is_whole = [](double count) { return std::abs(count - std::round(count)) <= 1e-6 * std::max(1.0, count); };
  const double fewest_steps = std::max(1.0, std::ceil(control_period / max_physics_dt - ratio_tolerance));
  const double most_steps = std::max(fewest_steps, std::floor(control_period / min_physics_dt + ratio_tolerance));
  for (double steps = fewest_steps; steps <= most_steps; ++steps) {
    const double step = control_period / steps;
    if (std::ranges::all_of(delays, [&](double delay) { return is_whole(delay / step); })) { return step; }
  }
  throw std::invalid_argument("no physics step of at least min_physics_dt divides the control period and the delays");
}

[[nodiscard]] inline auto physics_step_for(const SimulationConfig& config) -> double
{
  return physics_step_for(
    config.control_period, config.max_physics_dt, { config.sensing_delay, config.actuation_delay });
}

struct TrackingErrors
{
  double lateral{};
  double heading{};
  double speed{};
};

// Plant, controller, drive interface and guidance. The guidance, the controller and the drive interface run every
// control period, with zero-order hold, on the measured state. The plant integrates every physics step. The waypoint
// score (mission()) uses the true state of the plant at every physics step. Any VehiclePlant, TrackingController and
// DriveInterface can be injected. The link between the controller and the plant is direct, or a MAVLink link to an
// autopilot (MavlinkGuidedLink): the autopilot then streams what the controller measures, and the setpoint goes to it
// as a frame.
template<typename Plant,
  TrackingController Controller,
  DriveInterface Drive = DirectDrive,
  typename Link = DirectLink>
  requires VehiclePlant<Plant, typename Drive::Command>
class ClosedLoopSimulation
{
  static constexpr bool over_mavlink = std::same_as<Link, MavlinkGuidedLink>;

public:
  ClosedLoopSimulation(SimulationConfig config, Plant plant, Controller controller, Drive drive = {}, Link link = {})
    : config_{ config }, physics_dt_{ physics_step_for(config) },
      plant_{ std::move(plant) }, controller_{ std::move(controller) }, drive_{ std::move(drive) },
      link_{ std::move(link) },
      random_{ config.seed }, yaw_acceleration_{ config.yaw_acceleration_time_constant },
      gnss_adapter_{ config.gnss_antenna }, wheel_motion_{ config.wheel_motion },
      body_attitude_{ config.suspension }, guidance_{ config.guidance }
  {
    guidance_.set_speed_profile(config.speed_profile);
    start_receiver();
    start_imu_unit();
    start_scalar_sensors();
  }

  void step()
  {
    record_sensors();
    if constexpr (over_mavlink) { publish_telemetry(); }
    if (step_count_ % control_interval_steps() == 0) { run_controller(); }
    apply_commands_that_arrive();
    plant_.step(drive_command_, physics_dt_);
    if constexpr (requires { plant_.wheel_speed(); }) { wheel_distance_ += plant_.wheel_speed() * physics_dt_; }
    sample_imu();
    ++step_count_;
    if (mission_) {
      mission_->update(plant_.state(), time());
      score_log_.record(mission_->history());
    }
  }

  void reset(const VehicleState& state)
  {
    plant_.reset(state);
    controller_.reset();
    drive_.reset();
    command_ = {};
    drive_command_ = {};
    commands_in_flight_.clear();
    sensor_history_.clear();
    if constexpr (over_mavlink) { link_.reset(); }
    wheel_distance_ = 0.0;
    step_count_ = 0;
    step_at_step_change_ = 0;
    time_at_step_change_ = 0.0;
    last_control_step_.reset();
    last_control_time_.reset();
    last_output_ = {};
    yaw_acceleration_.reset();
    yaw_acceleration_estimate_ = 0.0;
    imu_sample_.reset();
    if (gnss_) { gnss_->reset(); }
    gnss_adapter_.reset();
    start_imu_unit();
    start_scalar_sensors();
    guidance_.reset();
    score_log_ = control::WaypointLog{};
    if (mission_) {
      // Copy the course first: emplace destroys the current mission and its course before it constructs the new one.
      auto course = mission_->course();
      mission_.emplace(std::move(course), control::mission_params(config_.guidance));
      start_score();
    }
  }

  // Park stops the vehicle and holds it. Drive follows the command again (see GuidanceRunner::set_gear).
  void set_gear(control::Gear gear) { guidance_.set_gear(gear); }
  // See GuidanceRunner::wait_at.
  void wait_at(std::optional<double> distance) { guidance_.wait_at(distance); }
  void set_local_costmap(std::shared_ptr<costmap::Costmap> costmap) { guidance_.set_local_costmap(std::move(costmap)); }
  // See GuidanceRunner::set_ground_recorder.
  void set_ground_recorder(std::optional<control::GroundRecorderParams> params)
  {
    guidance_.set_ground_recorder(std::move(params));
  }
  // The readings of the ground for the planner's map, since the last call (see GuidanceRunner::take_ground_readings).
  auto take_ground_readings() -> std::vector<costmap::GroundReading> { return guidance_.take_ground_readings(); }
  void set_zones(std::vector<costmap::Zone> zones, costmap::Footprint footprint)
  {
    guidance_.set_zones(std::move(zones), std::move(footprint));
  }
  // Stops the vehicle as an urgent stop brakes and latches in Park (see GuidanceRunner::emergency_stop).
  void emergency_stop() { guidance_.emergency_stop(); }
  void release_emergency_stop() { guidance_.release_emergency_stop(); }

  void command_heading_speed(const HeadingSpeedCommand& command)
  {
    guidance_.command_heading_speed(command);
    mission_.reset();
  }

  // Drops the route or the heading command of a vehicle at rest (see GuidanceRunner::clear_command).
  void clear_command()
  {
    guidance_.clear_command();
    mission_.reset();
  }

  // Throws std::invalid_argument when there are fewer than two distinct waypoints.
  void follow_waypoints(const std::vector<Waypoint>& waypoints, PathClosure closure)
  {
    guidance_.follow_waypoints(waypoints, closure, config_.speed_profile);
    mission_.emplace(guidance_.mission()->course(), control::mission_params(config_.guidance));
    start_score();
    controller_.reset();
  }

  // Adds waypoints after the end of the open route (see GuidanceRunner::append_waypoints). The controller keeps its
  // plan, so the vehicle drives on through the join. The waypoint score of the new course starts again, and the score
  // log keeps the waypoints passed before.
  void append_waypoints(const std::vector<Waypoint>& waypoints)
  {
    guidance_.append_waypoints(waypoints);
    mission_.emplace(guidance_.mission()->course(), control::mission_params(config_.guidance));
    start_score();
  }

  void disturb(double lateral_offset, double yaw_offset) { plant_.displace(lateral_offset, yaw_offset); }

  // Applies a scripted fault to the GNSS receiver (see GnssReceiver::add_fault). False without a receiver: the truth
  // provider or the autopilot gives the estimate.
  auto add_gnss_fault(const GnssFault& fault) -> bool
  {
    if (not gnss_) { return false; }
    gnss_->add_fault(fault);
    return true;
  }

  void set_config(const SimulationConfig& config)
  {
    const double physics_dt = physics_step_for(config);
    const bool profile_changed = config.speed_profile != config_.speed_profile;
    if (config.yaw_acceleration_time_constant != config_.yaw_acceleration_time_constant) {
      yaw_acceleration_ = YawAccelerationFilter{ config.yaw_acceleration_time_constant };
    }
    guidance_.set_params(config.guidance);
    if (profile_changed) { guidance_.set_speed_profile(config.speed_profile); }
    const bool sensors_changed =
      config.sensors != config_.sensors or not config.gnss_antenna.isApprox(config_.gnss_antenna);
    const auto previous_sensors = config_.sensors;
    const double previous_full_drive = config_.full_drive;
    const bool imu_changed = config.sensors != config_.sensors or not config.imu_mount.isApprox(config_.imu_mount)
                             or config.suspension != config_.suspension
                             or config.tilt_time_constant != config_.tilt_time_constant
                             or config.wheel_motion != config_.wheel_motion
                             or config.yaw_acceleration_time_constant != config_.yaw_acceleration_time_constant;
    config_ = config;
    if (sensors_changed) { start_receiver(); }
    if (imu_changed) { start_imu_unit(); }
    if (config.sensors != previous_sensors or config.full_drive != previous_full_drive) { start_scalar_sensors(); }
    if (physics_dt != physics_dt_) {
      time_at_step_change_ = time();
      step_at_step_change_ = step_count_;
      physics_dt_ = physics_dt;
    }
    if (mission_) {
      mission_->set_params(control::mission_params(config.guidance));
      if (profile_changed) { mission_->set_speed_profile(config.speed_profile); }
    }
  }

  [[nodiscard]] auto time() const -> double
  {
    return time_at_step_change_ + static_cast<double>(step_count_ - step_at_step_change_) * physics_dt_;
  }
  [[nodiscard]] auto physics_dt() const -> double { return physics_dt_; }
  // The physics steps in each control period.
  [[nodiscard]] auto control_interval_steps() const -> std::int64_t
  {
    return std::llround(config_.control_period / physics_dt_);
  }
  [[nodiscard]] auto config() const -> const SimulationConfig& { return config_; }
  [[nodiscard]] auto controller() -> Controller& { return controller_; }
  [[nodiscard]] auto controller() const -> const Controller& { return controller_; }
  [[nodiscard]] auto plant() -> Plant& { return plant_; }
  [[nodiscard]] auto plant() const -> const Plant& { return plant_; }
  [[nodiscard]] auto drive() -> Drive& { return drive_; }
  [[nodiscard]] auto drive() const -> const Drive& { return drive_; }
  [[nodiscard]] auto link() const -> const Link& { return link_; }
  // The drive command that the plant applies now. With an actuation delay, it is the command that the controller issued
  // one delay ago.
  [[nodiscard]] auto drive_command() const -> const typename Drive::Command& { return drive_command_; }
  [[nodiscard]] auto command() const -> const ControlInput& { return command_; }
  [[nodiscard]] auto last_output() const -> const ControllerOutput& { return last_output_; }
  [[nodiscard]] auto reference() const -> const ReferenceTrajectory& { return reference_; }
  // The waypoint score, from the true state of the plant.
  [[nodiscard]] auto mission() const -> const std::optional<WaypointMission>& { return mission_; }
  // The waypoints passed on every route since the reset, scored from the true state of the plant.
  [[nodiscard]] auto score_log() const -> const std::vector<control::LoggedWaypoint>& { return score_log_.entries(); }
  [[nodiscard]] auto guidance() const -> const GuidanceRunner& { return guidance_; }
  [[nodiscard]] auto mode() const -> GuidanceMode { return guidance_.status().mode; }
  [[nodiscard]] auto heading_command() const -> const HeadingSpeedCommand& { return guidance_.heading_command(); }
  [[nodiscard]] auto errors() const -> const TrackingErrors& { return errors_; }
  // The grip and the resistance that the controller learned, as guidance and the planner receive them.
  [[nodiscard]] auto learned_ground() const -> control::LearnedGround
  {
    return { .grip = learned_grip(), .resistance = learned_resistance() };
  }
  // The state of the vehicle as the control side knows it: the measurement of the last control cycle. Before the first
  // cycle, it is the state at the start.
  [[nodiscard]] auto measured_state() const -> VehicleState
  {
    return last_control_step_ ? guidance_.last_measured().value_or(plant_.state()) : plant_.state();
  }
  [[nodiscard]] auto impasse_reports() const -> const std::vector<ImpasseReport>&
  {
    return guidance_.status().impasse_reports;
  }

  // Optional callback that runs at each control cycle before the controller solves. It receives the controller and the
  // estimate of the cycle, and no plant. It gives the controller what the estimate holds (for example the local ground
  // slope, see control::local_ground_hook), and no terrain map.
  using ControlHook = std::function<void(Controller&, const StateEstimate&)>;
  void set_control_hook(ControlHook hook) { control_hook_ = std::move(hook); }

private:
  // What the controller measures at one control cycle.
  struct Measurement
  {
    StateEstimate estimate;
    std::optional<ImuReading> imu;
    std::optional<Reading> turn;
    std::optional<Reading> wheel_speed;
    std::optional<DriveMeasurement> drive;
  };

  // The sensors of the simulation, one sensing delay old, with their noise, and the estimate.
  // - The truth provider gives the estimate without a GNSS receiver: the measured state, with the noise of the
  //   simulation as its covariance. With a receiver, the latest-value adapter gives it from the newest fix, and nothing
  //   until the first fix arrives.
  // - The slope is the true slope under the vehicle.
  // - The turn is the true position of the actuator, with no noise.
  auto measure_directly() -> std::optional<Measurement>
  {
    auto& record = delayed_record();
    const auto measured = measure(record);
    auto estimate = truth_estimate(measured, record.time);
    std::optional<ImuReading> imu;
    std::optional<Reading> wheel_speed;
    if (raw_imu_) {
      wheel_speed = read_wheel_speed(record);
      imu = measure_raw_imu(wheel_speed);
    } else {
      imu = measure_imu(record);
    }
    if (gnss_) {
      for (const auto& reading : gnss_->arrived(time())) { gnss_adapter_.receive(reading); }
      const auto heading = read_heading(measured, record.time);
      if (not heading) { return std::nullopt; }
      const auto from_fix =
        gnss_adapter_.estimate(*heading, imu ? std::optional{ imu->yaw_rate } : std::nullopt);
      if (not from_fix) { return std::nullopt; }
      estimate = *from_fix;
    }
    if constexpr (requires { plant_.terrain(); }) {
      const auto truth = ground_truth_slope(plant_.terrain(), record.state);
      estimate.slope = truth.slope;
      estimate.slope_trend = truth.trend;
    }
    last_estimate_ = estimate;
    if (not raw_imu_) { wheel_speed = read_wheel_speed(record); }
    return Measurement{ .estimate = estimate,
      .imu = imu,
      .turn = read_turn(record),
      .wheel_speed = wheel_speed,
      .drive = measure_drive(record) };
  }

  // The measured state as an estimate of the ground truth, with the noise of the simulation as its covariance.
  [[nodiscard]] auto truth_estimate(const VehicleState& measured, double measured_at) const -> StateEstimate
  {
    auto estimate = control::exact_estimate(measured, measured_at);
    const auto& noise = config_.noise;
    estimate.pose_covariance.diagonal() =
      Eigen::Vector3d{ noise.position * noise.position, noise.position * noise.position, noise.yaw * noise.yaw };
    estimate.speed_variance = noise.speed * noise.speed;
    return estimate;
  }

  // What the companion parsed from the telemetry of the autopilot. Nothing until it has a position and a heading.
  // - The estimate is the autopilot's solution, with the noise of the simulation as its covariance. The slope comes
  //   from the attitude, with autopilot_slope_deviation. The attitude gives no trend.
  // - No turn: the vehicle has no steering-angle sensor. The steering output of the autopilot leads the wheels by the
  //   steering lag and rate limit, and as a turn it teaches the controller a wrong turn response.
  // - The drive is the throttle output of the autopilot: what it commands, before the drive lag and any wheel spin. Its
  //   value carries the drive into the prediction of a speed-driven controller. It does not show what the tires pass,
  //   so its tolerance is unbounded, and the slip reading does not judge the grip from it.
  auto measure_over_link() -> std::optional<Measurement>
  {
    const auto companion = link_.receive();
    if (not companion.state) { return std::nullopt; }
    auto estimate = truth_estimate(*companion.state, companion.measured_at);
    estimate.position_source = control::PositionSource::external_filter;
    std::optional<ImuReading> imu;
    if (companion.imu) {
      imu = to_base_link(*companion.imu, config_.imu_mount, companion.yaw_acceleration);
      imu->measured_at = companion.measured_at;
      imu->deviations = base_link_deviations(config_.imu_mount,
        { .acceleration = config_.noise.acceleration, .angular_rate = config_.noise.yaw_rate },
        control::YawAccelerationFilter{ link_.params().yaw_acceleration_time_constant }.deviation(
          config_.noise.yaw_rate, 1.0 / link_.params().rates.imu));
      auto slope = control::slope_from_gravity(*imu, estimate.state.yaw);
      constexpr double variance = autopilot_slope_deviation * autopilot_slope_deviation;
      slope.covariance = variance * Eigen::Matrix2d::Identity();
      estimate.slope = slope;
    }
    std::optional<DriveMeasurement> drive;
    if (companion.throttle) {
      drive = DriveMeasurement{ .value = link_.drive(*companion.throttle),
        .tolerance = std::numeric_limits<double>::infinity(),
        .measured_at = companion.measured_at };
    }
    std::optional<Reading> wheel_speed;
    if (companion.wheel_speed) {
      wheel_speed = Reading{ .value = *companion.wheel_speed,
        .standard_deviation = config_.noise.wheel_speed,
        .measured_at = companion.measured_at };
    }
    return Measurement{
      .estimate = estimate, .imu = imu, .turn = std::nullopt, .wheel_speed = wheel_speed, .drive = drive
    };
  }

  // The autopilot streams what it measures: the sensors of the simulation, one sensing delay old, with their noise.
  void publish_telemetry()
  {
    if (not link_.telemetry_due(time())) { return; }
    auto& record = delayed_record();
    if (not record.imu_sample) {
      sample_imu();
      record.imu_sample = imu_sample_;
      record.yaw_acceleration = yaw_acceleration_estimate_;
    }
    link_.publish(time(),
      { .measured_at = record.time,
        .state = measure(record),
        .lateral_velocity = record.lateral_velocity,
        .imu = *record.imu_sample,
        .wheel_distance = record.wheel_distance,
        .steering = record.steering_output,
        .throttle = record.throttle_output });
  }

  // The score of a new course: its waypoints take their routes from the guidance.
  void start_score()
  {
    score_log_.start_course(guidance_.course_origins());
    mission_->update(plant_.state(), time());
    score_log_.record(mission_->history());
  }

  void run_controller()
  {
    std::optional<Measurement> measurement;
    if constexpr (over_mavlink) {
      measurement = measure_over_link();
      if (not measurement) { return; }
    } else {
      measurement = measure_directly();
      if (not measurement) { return; }
    }
    const auto& measured = measurement->estimate.state;
    if (control_hook_) { control_hook_(controller_, measurement->estimate); }
    reference_ = guidance_.update(
      { .estimate = measurement->estimate,
        .imu = measurement->imu,
        .learned = { .grip = learned_grip(), .resistance = learned_resistance() },
        .readings = ground_readings() },
      controller_.horizon_steps(),
      controller_.step_dt());

    const double elapsed = time_since_last_control();
    last_control_step_ = step_count_;
    last_control_time_ = time();

    last_output_ = controller_.compute(ControlRequest{ .estimate = measurement->estimate,
      .reference = reference_,
      .previous_command = command_,
      .elapsed = elapsed,
      .time = time(),
      .imu = measurement->imu,
      .measured_turn = measurement->turn,
      .wheel_speed = measurement->wheel_speed,
      .drive = measurement->drive });
    command_ = last_output_.command;
    guidance_.report_solve(measurement->estimate.valid_at, control::is_usable(last_output_.diagnostics.status));
    CommandInFlight in_flight{ .arrival_step = step_count_ + actuation_delay_steps(),
      .command = drive_.command(
        { .output = last_output_, .measured = measured, .plan_step = controller_.step_dt(), .period = elapsed }) };
    if constexpr (over_mavlink) { in_flight.frame = link_.transmit(in_flight.command, time()); }
    commands_in_flight_.push_back(std::move(in_flight));
    update_errors();
  }

  [[nodiscard]] auto actuation_delay_steps() const -> std::int64_t
  {
    return std::llround(config_.actuation_delay / physics_dt_);
  }

  // What the sensors read at the start of one physics step, before the noise of the reading. A sample of an IMU at a
  // mount has its noise already (see sample_imu).
  struct SensorRecord
  {
    double time{};// [s]
    VehicleState state;
    double turn{};
    std::optional<MountedImuReading> imu_sample{};
    double yaw_acceleration{};// [rad/s²] the filtered gyro derivative at the time of imu_sample
    std::optional<ImuReading> imu{};// an IMU without a mount
    std::optional<double> wheel_speed{};
    std::optional<double> drive{};
    std::optional<SideDrives> side_drives{};
    double lateral_velocity{};// [m/s] for the telemetry of an autopilot and the GNSS receiver
    double wheel_distance{};// [m] rolled since the start, for the telemetry of an autopilot
    double steering_output{};// the steering output of an autopilot, −1 to 1
    double throttle_output{};// the throttle output of an autopilot, −1 to 1
  };

  void record_sensors()
  {
    SensorRecord record{ .time = time(), .state = plant_.state(), .turn = plant_.actuators().turn };
    if constexpr (requires { plant_.imu(); }) {
      if constexpr (std::same_as<decltype(plant_.imu()), MountedImuReading>) {
        record.imu_sample = imu_sample_;
        record.yaw_acceleration = yaw_acceleration_estimate_;
      } else {
        record.imu = plant_.imu();
      }
    }
    if constexpr (requires { plant_.wheel_speed(); }) { record.wheel_speed = plant_.wheel_speed(); }
    if constexpr (requires { plant_.lateral_slip(); }) { record.lateral_velocity = plant_.lateral_slip(); }
    if (gnss_) { gnss_->update(record.state, record.lateral_velocity, record.time); }
    if (wheel_sensor_ and record.wheel_speed) {
      wheel_sensor_->update(motor_wheel_speed(config_.sensors.wheel_speed, *record.wheel_speed), record.time);
    }
    if (steering_sensor_) { steering_sensor_->update(record.turn, record.time); }
    if constexpr (requires { plant_.steering(); }) { record.steering_output = plant_.steering(); }
    if constexpr (requires { plant_.throttle(); }) { record.throttle_output = plant_.throttle(); }
    record.wheel_distance = wheel_distance_;
    if constexpr (requires { plant_.applied_drive(); }) {
      record.drive = plant_.applied_drive();
      if (compass_) {
        const double fraction = config_.full_drive > 0.0 ? *record.drive / config_.full_drive : 0.0;
        compass_->update(
          compass_heading(record.state.yaw, config_.sensors.compass.drive_coupling, fraction), record.time);
      }
      if constexpr (requires { plant_.applied_side_drives(); }) {
        record.side_drives = plant_.applied_side_drives();
      }
    }
    sensor_history_.push_back(std::move(record));
  }

  // The record that is one sensing delay old, or the first record when less than one sensing delay has passed. The
  // records before it go.
  [[nodiscard]] auto delayed_record() -> SensorRecord&
  {
    constexpr double time_tolerance{ 1e-9 };
    const double measured_by = time() - config_.sensing_delay + time_tolerance;
    while (sensor_history_.size() > 1 and sensor_history_[1].time <= measured_by) { sensor_history_.pop_front(); }
    return sensor_history_.front();
  }

  // The plant applies the latest command that has arrived. The commands arrive in the order that the controller issued
  // them. Over MAVLink, the autopilot parses each frame when it arrives.
  void apply_commands_that_arrive()
  {
    while (not commands_in_flight_.empty() and commands_in_flight_.front().arrival_step <= step_count_) {
      auto& arrived = commands_in_flight_.front();
      bool accepted = true;
      if constexpr (over_mavlink) {
        const auto setpoint = link_.deliver(arrived.frame);
        accepted = setpoint.has_value();
        if (setpoint) { drive_command_ = *setpoint; }
      } else {
        drive_command_ = arrived.command;
      }
      if constexpr (requires { plant_.command_arrived(); }) {
        if (accepted) { plant_.command_arrived(); }
      }
      commands_in_flight_.pop_front();
    }
  }

  // A count of steps gives the time exactly while the physics step stays the same.
  [[nodiscard]] auto time_since_last_control() const -> double
  {
    if (not last_control_step_) { return config_.control_period; }
    if (*last_control_step_ >= step_at_step_change_) {
      return static_cast<double>(step_count_ - *last_control_step_) * physics_dt_;
    }
    return time() - *last_control_time_;
  }

  // What the controller measured of the ground in its last cycle, when it measures it.
  [[nodiscard]] auto ground_readings() const -> control::GroundReadings
  {
    control::GroundReadings readings;
    if constexpr (requires { controller_.grip_reading(); }) { readings.grip = controller_.grip_reading(); }
    if constexpr (requires { controller_.resistance_reading(); }) {
      readings.resistance = controller_.resistance_reading();
    }
    return readings;
  }

  // The grip that the controller learned, when it learns one. The reference plans within it.
  [[nodiscard]] auto learned_grip() const -> std::optional<double>
  {
    if constexpr (requires { controller_.grip(); }) {
      return controller_.grip();
    } else {
      return std::nullopt;
    }
  }

  // The deceleration beyond its model that the controller felt, when it learns one. A deceleration lower than the
  // model gives zero: the planner does not plan with ground that is easier than its map.
  [[nodiscard]] auto learned_resistance() const -> double
  {
    if constexpr (requires { controller_.disturbance(); }) {
      return std::max(0.0, controller_.disturbance());
    } else {
      return 0.0;
    }
  }

  // The surface speed of the driven wheels or sides, when the plant senses it.
  [[nodiscard]] auto measure_wheel_speed(const SensorRecord& record) -> std::optional<Reading>
  {
    if (not record.wheel_speed) { return std::nullopt; }
    double reading = *record.wheel_speed;
    add_noise(reading, config_.noise.wheel_speed);
    return Reading{ .value = reading, .standard_deviation = config_.noise.wheel_speed, .measured_at = record.time };
  }

  // The drive that the motors of the plant apply, with the tolerance of the sensors, when the plant senses it. A plant
  // with a motor for each side gives the reading of each motor, and the drive is their sum.
  [[nodiscard]] auto measure_drive(const SensorRecord& record) -> std::optional<DriveMeasurement>
  {
    if (not record.drive or not config_.drive_sensor_tolerance) { return std::nullopt; }
    if (record.side_drives) {
      auto sides = *record.side_drives;
      add_noise(sides.left, config_.noise.drive);
      add_noise(sides.right, config_.noise.drive);
      return DriveMeasurement{ .value = sides.left + sides.right,
        .tolerance = *config_.drive_sensor_tolerance,
        .sides = sides,
        .measured_at = record.time };
    }
    double reading = *record.drive;
    add_noise(reading, config_.noise.drive);
    return DriveMeasurement{
      .value = reading, .tolerance = *config_.drive_sensor_tolerance, .measured_at = record.time
    };
  }

  // An IMU at a mount samples every physics step, in its own axes, with its noise there. The yaw acceleration filter
  // runs on each sample. A raw IMU unit reads the plant's IMU with the tilt of the body, at the end of the step.
  void sample_imu()
  {
    if constexpr (requires { plant_.imu(); }) {
      if constexpr (std::same_as<decltype(plant_.imu()), MountedImuReading>) {
        if (imu_unit_) {
          const auto truth = plant_.imu();
          const Eigen::Vector3d acceleration = config_.imu_mount.linear() * truth.acceleration;
          const auto tilt = body_attitude_.update(acceleration.x(), acceleration.y(), physics_dt_);
          std::optional<Eigen::Matrix3d> ground;
          if constexpr (requires { plant_.terrain(); }) {
            const auto& state = plant_.state();
            const auto frame = contact_frame(plant_.terrain(), state.x, state.y, state.yaw);
            ground = Eigen::Matrix3d{};
            ground->col(0) = frame.forward;
            ground->col(1) = frame.left;
            ground->col(2) = frame.normal;
          }
          imu_unit_->update(truth, tilt, time() + physics_dt_, ground);
          return;
        }
        auto reading = plant_.imu();
        for (int axis = 0; axis < 3; ++axis) {
          add_noise(reading.acceleration[axis], config_.noise.acceleration);
          add_noise(reading.angular_rate[axis], config_.noise.yaw_rate);
        }
        const double yaw_rate = (config_.imu_mount.linear() * reading.angular_rate).z();
        yaw_acceleration_estimate_ = yaw_acceleration_.update(yaw_rate, physics_dt_);
        imu_sample_ = reading;
      }
    }
  }

  // The inertial measurement of the plant, when it has an IMU, as the motion of base_link. For an IMU at a mount, the
  // measurement path turns the latest sample into the axes of base_link and removes the lever arm of the mount, with
  // the filtered yaw acceleration.
  [[nodiscard]] auto measure_imu(SensorRecord& record) -> std::optional<ImuReading>
  {
    if constexpr (requires { plant_.imu(); }) {
      if constexpr (std::same_as<decltype(plant_.imu()), MountedImuReading>) {
        if (not record.imu_sample) {
          sample_imu();
          record.imu_sample = imu_sample_;
          record.yaw_acceleration = yaw_acceleration_estimate_;
        }
        return with_deviations(
          to_base_link(*record.imu_sample, config_.imu_mount, record.yaw_acceleration), record.time);
      } else {
        auto reading = *record.imu;
        add_noise(reading.longitudinal_acceleration, config_.noise.acceleration);
        add_noise(reading.lateral_acceleration, config_.noise.acceleration);
        add_noise(reading.yaw_rate, config_.noise.yaw_rate);
        return with_deviations(reading, record.time);
      }
    } else {
      return std::nullopt;
    }
  }

  // The reading with the time of its sample and its standard deviations: the noise of the simulation at the mount,
  // through the lever arm with the deviation of the yaw acceleration filter, which runs every physics step.
  [[nodiscard]] auto with_deviations(ImuReading reading, double measured_at) const -> ImuReading
  {
    reading.measured_at = measured_at;
    reading.deviations = base_link_deviations(config_.imu_mount,
      { .acceleration = config_.noise.acceleration, .angular_rate = config_.noise.yaw_rate },
      yaw_acceleration_.deviation(config_.noise.yaw_rate, physics_dt_));
    return reading;
  }

  // The IMU reading of base_link from the raw readings that arrived: the wheel speed gives the motion for the tilt
  // filter, compared with the latest estimate. Nothing before the first reading.
  [[nodiscard]] auto measure_raw_imu(const std::optional<Reading>& wheel_speed) -> std::optional<ImuReading>
  {
    if (wheel_speed) { wheel_motion_.add(*wheel_speed); }
    for (const auto& sample : imu_unit_->arrived(time())) {
      const double yaw_rate = (config_.imu_mount.linear() * sample.angular_rate).z();
      const auto motion = last_estimate_ ? wheel_motion_.motion(*last_estimate_, yaw_rate) : std::nullopt;
      raw_imu_reading_ = raw_imu_->update(sample, motion);
    }
    return raw_imu_reading_;
  }

  // The wheel speed from the motor-speed sensor of the sensor set, or the plant's wheel speed with the noise of the
  // simulation. The vehicle interface knows the least speed of its motor controller: a reading below it is no reading.
  [[nodiscard]] auto read_wheel_speed(const SensorRecord& record) -> std::optional<Reading>
  {
    if (not wheel_sensor_) { return measure_wheel_speed(record); }
    auto reading = wheel_sensor_->latest(time());
    if (reading and std::abs(reading->value) < config_.sensors.wheel_speed.min_speed) { return std::nullopt; }
    return reading;
  }

  // The heading for the latest-value adapter: the compass, which states the error of its drive coupling too, or the
  // measured yaw. Empty before the first compass reading.
  [[nodiscard]] auto read_heading(const VehicleState& measured, double measured_at) -> std::optional<Reading>
  {
    if (not compass_) {
      return Reading{ .value = measured.yaw, .standard_deviation = config_.noise.yaw, .measured_at = measured_at };
    }
    auto heading = compass_->latest(time());
    if (heading) {
      heading->standard_deviation = std::hypot(heading->standard_deviation, config_.sensors.compass.drive_coupling);
    }
    return heading;
  }

  // The turn: the true position of the actuator for the truth provider, the steering sensor's reading with a sensor
  // set, and none without a steering sensor.
  [[nodiscard]] auto read_turn(const SensorRecord& record) -> std::optional<Reading>
  {
    if (config_.sensors.ground_truth) {
      return Reading{ .value = record.turn, .standard_deviation = 0.0, .measured_at = record.time };
    }
    if (steering_sensor_) { return steering_sensor_->latest(time()); }
    return std::nullopt;
  }

  // The wheel-speed, compass and steering sensors of the sensor set, each when its rate is above 0 and the truth
  // provider does not give the estimate. Over MAVLink, the autopilot reads its own sensors.
  void start_scalar_sensors()
  {
    wheel_sensor_.reset();
    compass_.reset();
    steering_sensor_.reset();
    const auto& sensors = config_.sensors;
    if (over_mavlink or sensors.ground_truth) { return; }
    constexpr std::uint32_t wheel_seed_offset{ 3000 };
    constexpr std::uint32_t compass_seed_offset{ 4000 };
    constexpr std::uint32_t steering_seed_offset{ 5000 };
    if (sensors.wheel_speed.timing.rate > 0.0) {
      wheel_sensor_.emplace(sensors.wheel_speed.timing, sensors.wheel_speed.speed, config_.seed + wheel_seed_offset);
    }
    if (sensors.compass.timing.rate > 0.0) {
      compass_.emplace(sensors.compass.timing, sensors.compass.heading, config_.seed + compass_seed_offset);
    }
    if (sensors.steering.timing.rate > 0.0) {
      steering_sensor_.emplace(sensors.steering.timing, sensors.steering.angle, config_.seed + steering_seed_offset);
    }
  }

  // A raw IMU unit when the sensor set has an IMU, the truth provider does not give the estimate, and the plant has an
  // IMU at a mount. Over MAVLink, the autopilot reads its own IMU.
  void start_imu_unit()
  {
    imu_unit_.reset();
    raw_imu_.reset();
    raw_imu_reading_.reset();
    last_estimate_.reset();
    wheel_motion_ = control::WheelSpeedMotion{ config_.wheel_motion };
    body_attitude_ = BodyAttitude{ config_.suspension };
    if (config_.sensors.ground_truth or config_.sensors.imu.timing.rate <= 0.0) { return; }
    if constexpr (not over_mavlink and requires { plant_.imu(); }) {
      if constexpr (std::same_as<decltype(plant_.imu()), MountedImuReading>) {
        constexpr std::uint32_t imu_seed_offset{ 2000 };
        const auto& spec = config_.sensors.imu;
        imu_unit_.emplace(spec, config_.imu_mount, config_.seed + imu_seed_offset);
        raw_imu_.emplace(control::RawImuAdapterSettings{ .mount = config_.imu_mount,
          .deviations = { .acceleration = control::steady_deviation(spec.acceleration),
            .angular_rate = control::steady_deviation(spec.angular_rate) },
          .yaw_acceleration_time_constant = config_.yaw_acceleration_time_constant,
          .tilt_time_constant = config_.tilt_time_constant });
      }
    }
  }

  // A GNSS receiver when the sensor set has one and the truth provider does not give the estimate.
  void start_receiver()
  {
    gnss_.reset();
    gnss_adapter_ = control::LatestValueAdapter{ config_.gnss_antenna };
    if (config_.sensors.ground_truth or config_.sensors.gnss.timing.rate <= 0.0) { return; }
    constexpr std::uint32_t receiver_seed_offset{ 1000 };
    gnss_.emplace(config_.sensors.gnss, config_.gnss_antenna, config_.seed + receiver_seed_offset);
  }

  void add_noise(double& value, double standard_deviation)
  {
    if (standard_deviation > 0.0) { value += std::normal_distribution<double>{ 0.0, standard_deviation }(random_); }
  }

  [[nodiscard]] auto measure(const SensorRecord& record) -> VehicleState
  {
    auto measured = record.state;
    add_noise(measured.x, config_.noise.position);
    add_noise(measured.y, config_.noise.position);
    add_noise(measured.yaw, config_.noise.yaw);
    add_noise(measured.speed, config_.noise.speed);
    return measured;
  }

  void update_errors()
  {
    const auto& state = plant_.state();
    const auto& target = reference_.points.front();
    errors_ = TrackingErrors{ .lateral = mission_ ? mission_->lateral_error() : 0.0,
      .heading = wrap_angle(state.yaw - target.yaw),
      .speed = state.speed - target.speed };
  }

  SimulationConfig config_;
  double physics_dt_;
  Plant plant_;
  Controller controller_;
  Drive drive_;
  Link link_;
  double wheel_distance_{};
  std::mt19937 random_;
  YawAccelerationFilter yaw_acceleration_;
  double yaw_acceleration_estimate_{};
  std::optional<MountedImuReading> imu_sample_;
  std::optional<GnssReceiver> gnss_;
  control::LatestValueAdapter gnss_adapter_;
  std::optional<ImuUnit> imu_unit_;
  std::optional<control::RawImuAdapter> raw_imu_;
  std::optional<ImuReading> raw_imu_reading_;
  std::optional<StateEstimate> last_estimate_;// for the wheel speed's motion
  control::WheelSpeedMotion wheel_motion_;
  BodyAttitude body_attitude_;
  std::optional<ScalarSensor> wheel_sensor_;
  std::optional<ScalarSensor> compass_;
  std::optional<ScalarSensor> steering_sensor_;
  GuidanceRunner guidance_;
  std::optional<WaypointMission> mission_;
  control::WaypointLog score_log_;
  ReferenceTrajectory reference_;
  ControllerOutput last_output_;
  ControlInput command_{};
  typename Drive::Command drive_command_{};
  TrackingErrors errors_{};
  struct CommandInFlight
  {
    std::int64_t arrival_step{};
    typename Drive::Command command{};
    mavlink_link::Bytes frame{};// over MAVLink, the frame that carries the command
  };
  std::deque<CommandInFlight> commands_in_flight_;
  std::deque<SensorRecord> sensor_history_;
  std::int64_t step_count_{ 0 };
  std::optional<std::int64_t> last_control_step_;
  std::optional<double> last_control_time_;
  std::int64_t step_at_step_change_{ 0 };
  double time_at_step_change_{ 0.0 };
  ControlHook control_hook_;
};

}// namespace sim
