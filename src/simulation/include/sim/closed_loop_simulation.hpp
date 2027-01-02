#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <concepts>
#include <cstdint>
#include <deque>
#include <initializer_list>
#include <limits>
#include <memory>
#include <optional>
#include <random>
#include <set>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include <vector>

#include "control/angles.hpp"
#include "control/command_gate.hpp"
#include "control/control_runtime.hpp"
#include "control/direct_gate.hpp"
#include "control/drive_interface.hpp"
#include "control/estimate_switch.hpp"
#include "control/frame_transform.hpp"
#include "control/ground_estimator.hpp"
#include "control/guidance_runner.hpp"
#include "control/imu_mount.hpp"
#include "control/thread_cpu_time.hpp"
#include "control/latest_value_adapter.hpp"
#include "control/raw_imu.hpp"
#include "control/reference.hpp"
#include "control/sensor_spec.hpp"
#include "control/state_estimate.hpp"
#include "control/tracking_controller.hpp"
#include "control/waypoint_mission.hpp"
#include "control/wheel_speed_motion.hpp"
#include "estimation/state_estimator.hpp"
#include "sim/autopilot_filter.hpp"
#include "sim/autopilot_filter_health.hpp"
#include "sim/body_attitude.hpp"
#include "sim/body_motion.hpp"
#include "sim/gnss_receiver.hpp"
#include "sim/imu_unit.hpp"
#include "sim/scalar_sensor.hpp"
#include "sim/surface_contact.hpp"
#include "sim/ground_truth_slope.hpp"
#include "sim/mavlink_guided_link.hpp"
#include "sim/vehicle_plant.hpp"

namespace sim {

using control::ControlCycleInput;
using control::ControllerOutput;
using control::ControlRuntime;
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
using control::LearnsGround;
using control::MountedImuReading;
using control::NoGroundEstimator;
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

// What an operator can silence while the vehicle drives: the sensors, and the navigation filter of the vehicle, which
// then gives no newer estimate, as when its program stops.
enum class VehicleSensor { gnss, imu, compass, wheel_speed, steering, drive, navigation_filter };

inline constexpr std::array vehicle_sensors{ VehicleSensor::gnss,
  VehicleSensor::imu,
  VehicleSensor::compass,
  VehicleSensor::wheel_speed,
  VehicleSensor::steering,
  VehicleSensor::drive,
  VehicleSensor::navigation_filter };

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
  // The sensors of the vehicle. With ground_truth, the truth provider gives the estimate. Otherwise, in direct drive,
  // the state estimator gives it from the IMU, the GNSS receiver and the compass (see estimation::StateEstimator). A
  // set without one of the three uses the parts that need no filter:
  // - the latest-value adapter gives the position and the speed from the GNSS receiver, with the heading of the
  //   compass (or the measured yaw without one);
  // - the wheel speed is the motor speed (see motor_wheel_speed), and the turn is the steering sensor's reading, or
  //   none without one;
  // - an IMU at a mount reads raw, and the raw IMU adapter removes gravity with its tilt filter, which the wheel speed
  //   corrects (see control::WheelSpeedMotion).
  // Over MAVLink, the autopilot's solution is the estimate.
  control::SensorSet sensors{};
  // A silent sensor stays in the set and gives no readings, as with its cable pulled. The state estimator goes on with
  // the rest.
  std::set<VehicleSensor> silent_sensors{};
  // The measurement path's own copy of the GNSS antenna pose in base_link.
  Eigen::Isometry3d gnss_antenna{ Eigen::Isometry3d::Identity() };
  // How the body pitches and rolls on its suspension, as the raw IMU reads it. The state estimator takes this
  // deflection out of the slope.
  control::SuspensionResponse suspension{};
  control::GrippingSlip slip{};// for the state estimator
  estimation::NavigationFilterTuning filter_tuning{};// of the state estimator
  control::EstimateSwitchParams estimate_switch{};// from the state estimator to the filter of the autopilot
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

// The standard deviation of each component of the ground slope from the tilt of a raw IMU with no state estimator, which
// includes the sway of the body.
inline constexpr double tilt_slope_deviation{ 0.03 };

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

// The plant, its sensors and the control runtime (the guidance, the ground estimator, the controller and the drive
// interface). The runtime runs every control period, with zero-order hold, on the measured state. The plant integrates
// every physics step. The waypoint score (mission()) uses the true state of the plant at every physics step. Any
// VehiclePlant, TrackingController, ground estimator and DriveInterface can be injected. The link between the
// controller and the plant is direct, or a MAVLink link to an autopilot (MavlinkGuidedLink): the autopilot then streams
// what the controller measures, and the setpoint goes to it as a frame.
template<typename Plant,
  TrackingController Controller,
  LearnsGround Ground = NoGroundEstimator,
  DriveInterface Drive = DirectDrive,
  typename Link = DirectLink>
  requires VehiclePlant<Plant, typename Drive::Command>
class ClosedLoopSimulation
{
  static constexpr bool over_mavlink = std::same_as<Link, MavlinkGuidedLink>;
  static constexpr bool drives_actuators = std::same_as<typename Drive::Command, control::DriveCommand>;
  static constexpr bool takes_gate = drives_actuators or std::same_as<typename Drive::Command, control::GuidedCommand>;

public:
  // The proven last check of the commands for the actuators, or for an autopilot.
  using Gate = std::conditional_t<drives_actuators, control::DirectGate, control::CommandGate>;
  using GateLimits = std::conditional_t<drives_actuators, control::DirectGateLimits, control::CommandGateLimits>;

  ClosedLoopSimulation(SimulationConfig config,
    Plant plant,
    Controller controller,
    Ground ground = {},
    Drive drive = {},
    Link link = {})
    : config_{ config }, physics_dt_{ physics_step_for(config) },
      plant_{ std::move(plant) }, runtime_{ config.guidance, std::move(controller), std::move(ground), std::move(drive) },
      link_{ std::move(link) },
      random_{ config.seed }, imu_filter_{ config.yaw_acceleration_time_constant },
      gnss_adapter_{ config.gnss_antenna }, wheel_motion_{ config.wheel_motion },
      body_attitude_{ config.suspension }
  {
    runtime_.guidance().set_speed_profile(config.speed_profile);
    start_receiver();
    start_imu_unit();
    start_scalar_sensors();
    start_estimator();
  }

  void step()
  {
    record_sensors();
    if constexpr (over_mavlink) { publish_telemetry(); }
    if (step_count_ % control_interval_steps() == 0) { run_controller(); }
    apply_commands_that_arrive();
    plant_.step(drive_command_, physics_dt_);
    if constexpr (HasWheelSpeed<Plant>) { wheel_distance_ += plant_.wheel_speed() * physics_dt_; }
    sample_imu();
    ++step_count_;
    if (mission_) {
      mission_->update(scored_state(), time());
      score_log_.record(mission_->history());
    }
  }

  void reset(const VehicleState& state)
  {
    plant_.reset(state);
    runtime_.reset();
    drive_command_ = {};
    commands_in_flight_.clear();
    sensor_history_.clear();
    if constexpr (over_mavlink) {
      link_.reset();
      autopilot_health_.reset();
    }
    if (gate_) { gate_->reset(); }
    tell_gate_the_direction();
    wheel_distance_ = 0.0;
    step_count_ = 0;
    step_at_step_change_ = 0;
    time_at_step_change_ = 0.0;
    last_control_step_.reset();
    last_control_time_.reset();
    imu_filter_.reset();
    imu_motion_ = {};
    imu_sample_.reset();
    if (gnss_) { gnss_->reset(); }
    gnss_adapter_.reset();
    start_imu_unit();
    start_scalar_sensors();
    start_estimator();
    score_log_ = control::WaypointLog{};
    if (mission_) {
      // Copy the course first: emplace destroys the current mission and its course before it constructs the new one.
      auto course = mission_->course();
      mission_.emplace(std::move(course), control::mission_params(config_.guidance));
      start_score();
    }
  }

  // Park stops the vehicle and holds it. Drive follows the command again (see GuidanceRunner::set_gear).
  // Drive also asks the command gate to end its stop.
  void set_gear(control::Gear gear)
  {
    runtime_.guidance().set_gear(gear);
    if (gate_ and gear == control::Gear::drive) { gate_->release(); }
  }

  // The direction in which the vehicle travels from now on (see ControlRuntime::set_travel_direction).
  void set_travel_direction(control::TravelDirection direction)
  {
    runtime_.set_travel_direction(direction);
    tell_gate_the_direction();
  }

  // Guards the commands on their way to the link with a gate, or changes the limits of the present gate. When
  // the gate stops the vehicle, the gear goes to Park. Without this call, there is no gate.
  void set_command_gate(const GateLimits& limits)
    requires takes_gate
  {
    if (gate_) {
      gate_->set_limits(limits);
    } else {
      gate_.emplace(limits);
    }
    tell_gate_the_direction();
  }
  [[nodiscard]] auto command_gate() const -> const std::optional<Gate>& { return gate_; }

  // A silent controller gives no new commands, as when its program hangs. The sensors, the estimate, the link and the gate
  // go on.
  void silence_controller(bool silent) { controller_silent_ = silent; }

  // See GuidanceRunner::wait_at.
  void wait_at(std::optional<double> distance) { runtime_.guidance().wait_at(distance); }
  // See ControlRuntime::set_local_map.
  void set_local_map(std::optional<control::LocalMap> map) { runtime_.set_local_map(std::move(map)); }
  // Where the vehicle's `odom` truly lies on the ground of the simulation, for the sensors of its local map: they see the
  // ground from the true pose, and the vehicle puts it beside its pose in `odom`. Each control cycle updates it.
  [[nodiscard]] auto odom_on_ground() const -> std::shared_ptr<const control::FrameTransform> { return odom_on_ground_; }
  // See ControlRuntime::set_ground_snapshot.
  void set_ground_snapshot(std::shared_ptr<const costmap::GroundSnapshot> snapshot)
  {
    runtime_.set_ground_snapshot(std::move(snapshot));
  }
  // See ControlRuntime::set_ground_recorder.
  void set_ground_recorder(const std::optional<control::GroundRecorderParams>& params)
  {
    runtime_.set_ground_recorder(params);
  }
  // The readings of the ground for the planner's map, since the last call (see ControlRuntime::take_ground_readings).
  auto take_ground_readings() -> std::vector<costmap::GroundReading> { return runtime_.take_ground_readings(); }
  void set_zones(std::vector<costmap::Zone> zones, costmap::Footprint footprint)
  {
    runtime_.guidance().set_zones(std::move(zones), std::move(footprint));
  }
  // Stops the vehicle as an urgent stop brakes and latches in Park (see GuidanceRunner::emergency_stop).
  void emergency_stop() { runtime_.guidance().emergency_stop(); }
  void release_emergency_stop() { runtime_.guidance().release_emergency_stop(); }

  void command_heading_speed(const HeadingSpeedCommand& command)
  {
    runtime_.guidance().command_heading_speed(command);
    mission_.reset();
  }

  // Drops the route or the heading command of a vehicle at rest (see GuidanceRunner::clear_command).
  void clear_command()
  {
    runtime_.guidance().clear_command();
    mission_.reset();
  }

  // Throws std::invalid_argument when there are fewer than two distinct waypoints.
  void follow_waypoints(const std::vector<Waypoint>& waypoints, PathClosure closure)
  {
    runtime_.follow_waypoints(waypoints, closure, config_.speed_profile);
    start_score();
  }
  // The same with a course that is ready (see GuidanceRunner::follow_course).
  void follow_course(control::Course course)
  {
    runtime_.follow_course(std::move(course));
    start_score();
  }

  // Adds waypoints after the end of the open route (see ControlRuntime::append_waypoints). The controller keeps its
  // plan, so the vehicle drives on through the join. The waypoint score of the new course starts again, and the score
  // log keeps the waypoints passed before.
  void append_waypoints(const std::vector<Waypoint>& waypoints)
  {
    runtime_.append_waypoints(waypoints);
    start_score();
  }
  // The same with a course that is ready (see GuidanceRunner::append_course).
  void append_course(control::Course course, const std::vector<Waypoint>& waypoints)
  {
    runtime_.append_course(std::move(course), waypoints);
    start_score();
  }

  void disturb(double lateral_offset, double yaw_offset) { plant_.displace(lateral_offset, yaw_offset); }

  // Applies a scripted fault to the GNSS receiver (see GnssReceiver::add_fault). False without a receiver: the truth
  // provider gives the estimate. The receiver of an autopilot takes only an outage (see AutopilotFilterHealth).
  auto add_gnss_fault(const GnssFault& fault) -> bool
  {
    if constexpr (over_mavlink) { return autopilot_health_.add_fault(fault); }
    if (not gnss_) { return false; }
    gnss_->add_fault(fault);
    return true;
  }

  // Whether the vehicle has the sensor. Over MAVLink, the autopilot has them all. The truth provider stands in for the
  // GNSS receiver and the compass.
  [[nodiscard]] auto has_sensor(VehicleSensor sensor) const -> bool
  {
    if (over_mavlink) { return false; }
    switch (sensor) {
    case VehicleSensor::gnss:
      return gnss_.has_value();
    case VehicleSensor::imu:
      return HasMountedImu<Plant>;
    case VehicleSensor::compass:
      return compass_.has_value();
    case VehicleSensor::wheel_speed:
      return HasWheelSpeed<Plant>;
    case VehicleSensor::steering:
      return config_.sensors.ground_truth or steering_sensor_.has_value();
    case VehicleSensor::drive:
      return HasAppliedDrive<Plant> and config_.drive_sensor_tolerance.has_value();
    case VehicleSensor::navigation_filter:
      return estimator_.has_value();
    }
    return false;
  }

  // Silences the sensors of the set, and lets the others speak (see SimulationConfig::silent_sensors).
  void set_silent_sensors(std::set<VehicleSensor> sensors) { config_.silent_sensors = std::move(sensors); }

  void set_config(const SimulationConfig& config)
  {
    const double physics_dt = physics_step_for(config);
    const bool profile_changed = config.speed_profile != config_.speed_profile;
    if (config.yaw_acceleration_time_constant != config_.yaw_acceleration_time_constant) {
      imu_filter_ = control::MountedImuFilter{ config.yaw_acceleration_time_constant };
    }
    runtime_.guidance().set_params(config.guidance);
    if (profile_changed) { runtime_.guidance().set_speed_profile(config.speed_profile); }
    const bool sensors_changed =
      config.sensors != config_.sensors or not config.gnss_antenna.isApprox(config_.gnss_antenna);
    const bool estimator_changed =
      config.filter_tuning != config_.filter_tuning or config.estimate_switch != config_.estimate_switch;
    const auto previous_sensors = config_.sensors;
    const double previous_full_drive = config_.full_drive;
    const bool imu_changed = config.sensors != config_.sensors or not config.imu_mount.isApprox(config_.imu_mount)
                             or config.suspension != config_.suspension or config.slip != config_.slip
                             or config.tilt_time_constant != config_.tilt_time_constant
                             or config.wheel_motion != config_.wheel_motion
                             or config.yaw_acceleration_time_constant != config_.yaw_acceleration_time_constant;
    config_ = config;
    if (sensors_changed) { start_receiver(); }
    if (imu_changed) { start_imu_unit(); }
    if (config.sensors != previous_sensors or config.full_drive != previous_full_drive) { start_scalar_sensors(); }
    if (sensors_changed or imu_changed or estimator_changed or config.full_drive != previous_full_drive) {
      start_estimator();
    }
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
  [[nodiscard]] auto speed_profile() const -> const SpeedProfileParams& { return config_.speed_profile; }
  [[nodiscard]] auto controller() -> Controller& { return runtime_.controller(); }
  [[nodiscard]] auto controller() const -> const Controller& { return runtime_.controller(); }
  [[nodiscard]] auto ground_estimator() -> Ground& { return runtime_.ground_estimator(); }
  [[nodiscard]] auto ground_estimator() const -> const Ground& { return runtime_.ground_estimator(); }
  [[nodiscard]] auto plant() -> Plant& { return plant_; }
  [[nodiscard]] auto plant() const -> const Plant& { return plant_; }
  [[nodiscard]] auto drive() -> Drive& { return runtime_.drive(); }
  [[nodiscard]] auto drive() const -> const Drive& { return runtime_.drive(); }
  [[nodiscard]] auto link() const -> const Link& { return link_; }
  // The drive command that the plant applies now. With an actuation delay, it is the command that the controller issued
  // one delay ago.
  [[nodiscard]] auto drive_command() const -> const typename Drive::Command& { return drive_command_; }
  [[nodiscard]] auto command() const -> const ControlInput& { return runtime_.command(); }
  [[nodiscard]] auto last_output() const -> const ControllerOutput& { return runtime_.last_output(); }
  [[nodiscard]] auto reference() const -> const ReferenceTrajectory& { return runtime_.reference(); }
  // The waypoint score, from the true state of the plant.
  [[nodiscard]] auto mission() const -> const std::optional<WaypointMission>& { return mission_; }
  // The waypoints passed on every route since the reset, scored from the true state of the plant.
  [[nodiscard]] auto score_log() const -> const std::vector<control::LoggedWaypoint>& { return score_log_.entries(); }
  [[nodiscard]] auto guidance() const -> const GuidanceRunner& { return runtime_.guidance(); }
  [[nodiscard]] auto mode() const -> GuidanceMode { return runtime_.guidance().status().mode; }
  [[nodiscard]] auto heading_command() const -> HeadingSpeedCommand { return runtime_.guidance().heading_command(); }
  [[nodiscard]] auto errors() const -> const TrackingErrors& { return errors_; }
  // What the vehicle learned of the ground, with the readings of the last control cycle.
  [[nodiscard]] auto ground() const -> control::GroundEstimate { return runtime_.ground(); }
  // Whether the estimate comes from the filter of the autopilot, because the navigation filter of the vehicle failed.
  [[nodiscard]] auto uses_backup_filter() const -> bool { return estimate_switch_.uses_backup(); }
  // CPU time of the state estimator in the last control cycle [ms]. Empty when no estimator runs.
  [[nodiscard]] auto estimator_cpu_ms() const -> std::optional<double> { return estimator_cpu_ms_; }

  // The estimate of the last control cycle that gave a command. Empty before the first one.
  [[nodiscard]] auto last_estimate() const -> const std::optional<StateEstimate>& { return runtime_.last_estimate(); }
  // The state of the vehicle as the control side knows it: the measurement of the last control cycle. Before the first
  // cycle, it is the state at the start.
  [[nodiscard]] auto measured_state() const -> VehicleState
  {
    const auto& estimate = runtime_.last_estimate();
    return estimate ? estimate->state : plant_.state();
  }
  [[nodiscard]] auto impasse_reports() const -> const std::vector<ImpasseReport>&
  {
    return runtime_.guidance().status().impasse_reports;
  }

  // How the controller and the ground estimator predict the ground (see control::local_ground).
  void set_local_ground(const control::LocalGroundOptions& options) { runtime_.set_local_ground(options); }

private:
  // The sensors of the simulation, one sensing delay old, with their noise, and the estimate.
  // - The truth provider gives the estimate without a GNSS receiver: the measured state, with the noise of the
  //   simulation as its covariance. With a receiver, the latest-value adapter gives it from the newest fix, and nothing
  //   until the first fix arrives.
  // - The state estimator gives the slope with the estimate. The truth provider gives the true slope under the vehicle.
  //   With other sensors, the slope comes from the tilt of the IMU, with tilt_slope_deviation and no trend.
  // - The turn is the true position of the actuator, with no noise.
  auto measure_directly() -> ControlCycleInput
  {
    auto& record = delayed_record();
    if (estimator_) { return measure_with_estimator(record); }
    const auto measured = measure(record);
    auto estimate = truth_estimate(measured, record.time);
    std::optional<ImuReading> imu;
    std::optional<Reading> wheel_speed;
    if (raw_imu_) {
      wheel_speed = read_wheel_speed(record);
      imu = measure_raw_imu(wheel_speed);
    } else if (not silent(VehicleSensor::imu)) {
      imu = measure_imu(record);
    }
    if (gnss_) {
      for (const auto& reading : gnss_->arrived(time())) {
        if (not silent(VehicleSensor::gnss)) { gnss_adapter_.receive(reading); }
      }
      const auto heading = read_heading(measured, record.time);
      if (not heading) { return {}; }
      const auto from_fix =
        gnss_adapter_.estimate(*heading, imu ? std::optional{ imu->yaw_rate } : std::nullopt);
      if (not from_fix) { return {}; }
      estimate = *from_fix;
    }
    if (config_.sensors.ground_truth) {
      add_true_slope(estimate, record);
    } else if (imu) {
      estimate.slope = tilt_slope(*imu, estimate.state.yaw, tilt_slope_deviation);
    }
    last_estimate_ = estimate;
    if (not raw_imu_) { wheel_speed = read_wheel_speed(record); }
    return { .estimate = estimate,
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

  // What the companion parsed from the telemetry of the autopilot. Nothing until it has a position, a heading and the
  // time of the autopilot.
  // - The estimate is the autopilot's solution, with the quality that the autopilot states (see
  //   mavlink_link::AutopilotEstimateAdapter). The slope comes from the attitude, with a declared deviation. The
  //   attitude gives no trend.
  // - No turn: the vehicle has no steering-angle sensor. The steering output of the autopilot leads the wheels by the
  //   steering lag and rate limit, and as a turn it teaches the controller a wrong turn response.
  // - The drive is the throttle output of the autopilot: what it commands, before the drive lag and any wheel spin. Its
  //   value carries the drive into the prediction of a speed-driven controller. It does not show what the tires pass,
  //   so its tolerance is unbounded, and the slip reading does not judge the grip from it.
  auto measure_over_link() -> ControlCycleInput
  {
    const auto companion = link_.receive();
    const auto autopilot_estimate = link_.estimate(companion);
    if (not autopilot_estimate) { return {}; }
    auto estimate = *autopilot_estimate;
    std::optional<ImuReading> imu;
    if (companion.imu) {
      imu = companion.imu;
      imu->measured_at = estimate.valid_at;
      imu->deviations = base_link_deviations(config_.imu_mount,
        { .acceleration = config_.noise.acceleration, .angular_rate = config_.noise.yaw_rate },
        control::YawAccelerationFilter{ link_.params().yaw_acceleration_time_constant }.deviation(
          config_.noise.yaw_rate, 1.0 / link_.params().rates.imu));
      estimate.slope = tilt_slope(*imu, estimate.state.yaw, link_.estimate_settings().slope_deviation);
    }
    std::optional<DriveMeasurement> drive;
    if (companion.throttle) {
      drive = DriveMeasurement{ .value = link_.drive(*companion.throttle, runtime_.travel_direction()),
        .tolerance = std::numeric_limits<double>::infinity(),
        .measured_at = estimate.valid_at };
    }
    std::optional<Reading> wheel_speed;
    if (companion.wheel_speed) {
      wheel_speed = Reading{ .value = *companion.wheel_speed,
        .standard_deviation = config_.noise.wheel_speed,
        .measured_at = estimate.valid_at };
    }
    return { .estimate = estimate, .imu = imu, .turn = std::nullopt, .wheel_speed = wheel_speed, .drive = drive };
  }

  // The autopilot streams what it measures: the sensors of the simulation, one sensing delay old, with their noise.
  void publish_telemetry()
  {
    if (not link_.telemetry_due(time())) { return; }
    auto& record = delayed_record();
    if (not record.imu_sample) {
      sample_imu();
      record.imu_sample = imu_sample_;
      record.imu_motion = imu_motion_;
    }
    link_.publish(time(),
      { .measured_at = record.time,
        .state = measure(record),
        .lateral_velocity = record.lateral_velocity,
        .imu = *record.imu_sample,
        .wheel_distance = record.wheel_distance,
        .steering = record.steering_output,
        .throttle = record.throttle_output,
        .health = autopilot_health_.at(record.time,
          { .position = config_.noise.position, .speed = config_.noise.speed, .yaw = config_.noise.yaw }) });
  }

  // The direct gate takes the direction from each command.
  void tell_gate_the_direction()
  {
    if constexpr (std::same_as<Gate, control::CommandGate>) {
      if (gate_) { gate_->set_travel_direction(runtime_.travel_direction()); }
    }
  }

  // The true state of the plant in the travel frame of the control side, as the score of a route needs it.
  [[nodiscard]] auto scored_state() const -> VehicleState
  {
    const bool backs_up = runtime_.travel_direction() == control::TravelDirection::reverse;
    return backs_up ? control::in_travel_frame(plant_.state()) : plant_.state();
  }

  // The score of a new course: its waypoints take their routes from the guidance.
  void start_score()
  {
    mission_.emplace(runtime_.guidance().mission()->course(), control::mission_params(config_.guidance));
    score_log_.start_course(runtime_.guidance().course_origins());
    mission_->update(scored_state(), time());
    score_log_.record(mission_->history());
  }

  void run_controller()
  {
    if constexpr (over_mavlink) { request_time(); }
    const auto input = read_cycle_input();
    if constexpr (drives_actuators) {
      if (gate_) { gate_->take(control::speed_of(input.estimate)); }
    }
    const auto command = controller_silent_ ? std::nullopt : next_command(input);
    if (const auto guarded = pass_gate(command)) { send(*guarded); }
    if (command) { update_errors(); }
  }

  // The command of this control cycle. Empty before the first usable estimate.
  auto next_command(ControlCycleInput input) -> std::optional<typename Drive::Command>
  {
    input.time = time();
    input.elapsed = time_since_last_control();
    place_odom_on_ground(input.estimate);
    const auto command = runtime_.cycle(input);
    if (not command) { return std::nullopt; }
    last_control_step_ = step_count_;
    last_control_time_ = time();
    return *command;
  }

  // What the command gate gives for this control cycle, also without a new command. Without a gate, the command.
  auto pass_gate(const std::optional<typename Drive::Command>& command) -> std::optional<typename Drive::Command>
  {
    if constexpr (takes_gate) {
      if (gate_) {
        if (command) { gate_->take(*command, time()); }
        const auto guarded = gate_->update(time());
        if (gate_->is_stopping() and guidance().status().gear != control::Gear::park) {
          runtime_.guidance().set_gear(control::Gear::park);
        }
        return guarded;
      }
    }
    return command;
  }

  void send(const typename Drive::Command& command)
  {
    CommandInFlight in_flight{ .arrival_step = step_count_ + actuation_delay_steps(), .command = command };
    if constexpr (over_mavlink) { in_flight.frame = link_.transmit(in_flight.command, time()); }
    commands_in_flight_.push_back(std::move(in_flight));
  }

  // Compares the estimate with the true pose at its time. The record of the sensors has the true pose near that time.
  void place_odom_on_ground(const StateEstimate& estimate)
  {
    if (estimate.status.position == control::EstimateStatus::invalid) { return; }
    const auto& record = delayed_record();
    const auto& truth = record.state;
    const double traveled = truth.speed * (estimate.valid_at - record.time);
    const Eigen::Vector2d true_place{ truth.x + traveled * std::cos(truth.yaw), truth.y + traveled * std::sin(truth.yaw) };
    const auto& known = estimate.state;
    control::FrameTransform map_on_ground{ .rotation = truth.yaw - known.yaw };
    map_on_ground.translation = true_place - map_on_ground.apply({ known.x, known.y });
    *odom_on_ground_ = map_on_ground.after(estimate.odom_to_map);
  }

  // The companion asks for the time of the autopilot. The frame takes the way of the commands.
  void request_time()
  {
    if (auto frame = link_.time_request(time())) {
      commands_in_flight_.push_back(
        CommandInFlight{ .arrival_step = step_count_ + actuation_delay_steps(),
          .command = drive_command_,
          .frame = std::move(*frame) });
    }
  }

  // The estimate and the readings of this control cycle. Without an estimate yet, its statuses are invalid.
  auto read_cycle_input() -> ControlCycleInput
  {
    if constexpr (over_mavlink) {
      return measure_over_link();
    } else {
      return measure_directly();
    }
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
    ImuReading imu_motion{};// the motion of base_link from the samples up to imu_sample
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
    if constexpr (HasMountedImu<Plant>) {
      record.imu_sample = imu_sample_;
      record.imu_motion = imu_motion_;
    }
    if constexpr (HasWheelSpeed<Plant>) { record.wheel_speed = plant_.wheel_speed(); }
    if constexpr (HasLateralSlip<Plant>) { record.lateral_velocity = plant_.lateral_slip(); }
    if (gnss_ or imu_unit_ or compass_) {
      motion_ = body_motion(record);
      if (gnss_) { gnss_->update(motion_); }
      if (imu_unit_) { imu_unit_->update(motion_); }
    }
    if (wheel_sensor_ and record.wheel_speed) {
      wheel_sensor_->update(motor_wheel_speed(config_.sensors.wheel_speed, *record.wheel_speed), record.time);
    }
    if (steering_sensor_) { steering_sensor_->update(record.turn, record.time); }
    if constexpr (HasAutopilot<Plant>) {
      record.steering_output = plant_.steering();
      record.throttle_output = plant_.throttle();
    }
    record.wheel_distance = wheel_distance_;
    if constexpr (HasAppliedDrive<Plant>) {
      record.drive = plant_.applied_drive();
      if (compass_) {
        // The brakes hold a vehicle at rest, with no motor current.
        const bool moves = control::sign_of(travel_direction()) * record.state.speed > 0.0;
        const bool motor_drives = config_.full_drive > 0.0 and moves;
        const double fraction = motor_drives ? *record.drive / config_.full_drive : 0.0;
        compass_->update(compass_heading(motion_.heading(), config_.sensors.compass.drive_coupling, fraction), record.time);
      }
      if constexpr (HasSideDrives<Plant>) { record.side_drives = plant_.applied_side_drives(); }
    }
    sensor_history_.push_back(std::move(record));
  }

  // The gear of the plant. A plant with no reverse is always in forward gear.
  [[nodiscard]] auto travel_direction() const -> control::TravelDirection
  {
    if constexpr (HasTravelDirection<Plant>) { return plant_.travel_direction(); }
    return control::TravelDirection::forward;
  }

  // The true motion of the body: from the plant, when it has one. Otherwise the body is on the ground, tilted on its
  // suspension by the force on its IMU. A plant with no terrain
  // drives on level ground, and one with no IMU at a mount does not tilt.
  [[nodiscard]] auto body_motion(const SensorRecord& record) -> BodyMotion
  {
    if constexpr (HasBodyMotion<Plant>) {
      auto motion = plant_.body_motion();
      motion.time = record.time;
      return motion;
    }
    BodyTilt tilt;
    if constexpr (HasMountedImu<Plant>) {
      const Eigen::Vector3d force = config_.imu_mount.linear() * plant_.imu().acceleration;
      tilt = body_attitude_.update(force.x(), force.y(), physics_dt_);
    }
    control::Terrain terrain;
    if constexpr (HasTerrain<Plant>) { terrain = plant_.terrain(); }
    const auto& at = record.state;
    return motion_tracker_.update(at,
      record.lateral_velocity,
      contact_frame(terrain, at.x, at.y, at.yaw),
      terrain.height(at.x, at.y),
      tilt,
      record.time);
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
        const auto setpoint = link_.deliver(arrived.frame, time());
        accepted = setpoint.has_value();
        if (setpoint) { drive_command_ = *setpoint; }
      } else {
        drive_command_ = arrived.command;
      }
      if constexpr (HasAutopilot<Plant>) {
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

  // The surface speed of the driven wheels or sides, when the plant senses it.
  [[nodiscard]] auto measure_wheel_speed(const SensorRecord& record) -> std::optional<Reading>
  {
    if (not record.wheel_speed) { return std::nullopt; }
    double reading = *record.wheel_speed;
    add_noise(reading, config_.noise.wheel_speed);
    return Reading{ .value = reading, .standard_deviation = config_.noise.wheel_speed, .measured_at = record.time };
  }

  // The state estimator gives the estimate and the IMU reading, from the readings that arrived since the last cycle.
  // Nothing until it starts. When it fails, the filter of the autopilot takes its place (see control::EstimateSwitch):
  // the IMU reading and the slope then come from the tilt of the IMU, as from the attitude of the autopilot.
  auto measure_with_estimator(const SensorRecord& record) -> ControlCycleInput
  {
    const auto wheel_speed = read_wheel_speed(record);
    const auto drive = measure_drive(record);
    const auto heading = read_compass();
    const auto fixes = gnss_->arrivals(time());
    const auto imu_readings = imu_unit_->arrivals(time());
    const auto backup = measure_with_autopilot(record, fixes, imu_readings, wheel_speed);
    if (silent(VehicleSensor::navigation_filter)) {
      filter_was_silent_ = true;
    } else {
      if (std::exchange(filter_was_silent_, false)) { estimator_->reset(); }
      run_estimator(wheel_speed, drive, heading, fixes, imu_readings);
      filter_estimate_ = estimator_->estimate();
    }
    auto estimate = estimate_switch_.choose(filter_estimate_, backup, time());
    if (not estimate) { return {}; }
    auto imu = estimator_->imu();
    if (estimate_switch_.uses_backup()) {
      imu = raw_imu_reading_;
      if (imu) {
        imu->measured_at = estimate->valid_at;
        estimate->slope = tilt_slope(*imu, estimate->state.yaw, tilt_slope_deviation);
      }
    }
    return { .estimate = *estimate,
      .imu = imu,
      .turn = read_turn(record),
      .wheel_speed = wheel_speed,
      .drive = drive };
  }

  // The estimate of the autopilot's filter, and in raw_imu_reading_ the motion that its attitude gives.
  auto measure_with_autopilot(const SensorRecord& record,
    const std::vector<StreamSample<control::GnssReading>>& fixes,
    const std::vector<StreamSample<control::RawImuReading>>& imu_readings,
    const std::optional<Reading>& wheel_speed) -> std::optional<StateEstimate>
  {
    if (not fixes.empty() and not silent(VehicleSensor::gnss)) { autopilot_filter_->receive_fix(time()); }
    if (not silent(VehicleSensor::imu)) { autopilot_filter_->update(record.state, record.time); }
    const auto estimate = autopilot_filter_->estimate(time());
    if (wheel_speed) { wheel_motion_.add(*wheel_speed); }
    if (not silent(VehicleSensor::imu)) {
      for (const auto& reading : imu_readings) {
        const double yaw_rate = (config_.imu_mount.linear() * reading.value.angular_rate).z();
        const auto motion = estimate ? wheel_motion_.motion(*estimate, yaw_rate) : std::nullopt;
        raw_imu_reading_ = raw_imu_->update(reading.value, motion);
      }
    }
    return estimate;
  }

  // Gives the state estimator the readings that arrived since the last cycle.
  void run_estimator(const std::optional<Reading>& wheel_speed,
    const std::optional<DriveMeasurement>& drive,
    const std::optional<Reading>& heading,
    const std::vector<StreamSample<control::GnssReading>>& fixes,
    const std::vector<StreamSample<control::RawImuReading>>& imu_readings)
  {
    const double start_ms = control::thread_cpu_ms();
    estimator_->receive_wheel_speed(wheel_speed);
    estimator_->set_sliding(runtime_.ground().sliding);
    estimator_->set_held(command_holds());
    if (heading) {
      const bool motor_drives = drive and config_.full_drive > 0.0 and not estimator_->stands_still();
      estimator_->receive_compass(*heading, motor_drives ? drive->value / config_.full_drive : 0.0);
    }
    for (const auto& fix : fixes) {
      if (not silent(VehicleSensor::gnss)) { estimator_->receive(fix.value, fix.arrives_at); }
    }
    for (const auto& reading : imu_readings) {
      if (not silent(VehicleSensor::imu)) { estimator_->receive(reading.value, reading.arrives_at); }
    }
    estimator_cpu_ms_ = control::thread_cpu_ms() - start_ms;
  }

  // Whether the applied command holds a vehicle at rest: a torque drive that does not push it, or sides that stand
  // still.
  [[nodiscard]] auto command_holds() const -> bool
  {
    if constexpr (std::same_as<typename Drive::Command, control::DriveCommand>) {
      return drive_command_.acceleration <= 0.0;
    } else {
      constexpr double least_speed{ 0.01 };// [m/s]
      constexpr double least_yaw_rate{ 0.01 };// [rad/s]
      return std::abs(drive_command_.speed) < least_speed and std::abs(drive_command_.yaw_rate) < least_yaw_rate;
    }
  }

  [[nodiscard]] static auto tilt_slope(const ImuReading& imu, double yaw, double deviation) -> control::GroundSlope
  {
    auto slope = control::slope_from_gravity(imu, yaw);
    slope.covariance = deviation * deviation * Eigen::Matrix2d::Identity();
    return slope;
  }

  void add_true_slope(StateEstimate& estimate, const SensorRecord& record) const
  {
    if constexpr (HasTerrain<Plant>) {
      const auto truth = ground_truth_slope(plant_.terrain(), record.state);
      estimate.slope = truth.slope;
      estimate.slope_trend = truth.trend;
    }
  }

  // The drive that the motors of the plant apply, with the tolerance of the sensors, when the plant senses it. A plant
  // with a motor for each side gives the reading of each motor, and the drive is their sum.
  [[nodiscard]] auto measure_drive(const SensorRecord& record) -> std::optional<DriveMeasurement>
  {
    if (not record.drive or not config_.drive_sensor_tolerance or silent(VehicleSensor::drive)) { return std::nullopt; }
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

  // An IMU at a mount samples every physics step, in its own axes, with its noise there. The filter that gives
  // the motion of base_link runs on each sample. A raw IMU unit reads the motion of the body instead (see
  // record_sensors).
  void sample_imu()
  {
    if constexpr (HasMountedImu<Plant>) {
      if (imu_unit_) { return; }
      auto reading = plant_.imu();
      for (int axis = 0; axis < 3; ++axis) {
        add_noise(reading.acceleration[axis], config_.noise.acceleration);
        add_noise(reading.angular_rate[axis], config_.noise.yaw_rate);
      }
      imu_motion_ = imu_filter_.update(reading, config_.imu_mount, physics_dt_);
      imu_sample_ = reading;
    }
  }

  // The inertial measurement of the plant, when it has an IMU, as the motion of base_link. For an IMU at a mount, the
  // measurement path turns the samples into the axes of base_link and removes the lever arm of the mount (see
  // control::MountedImuFilter).
  [[nodiscard]] auto measure_imu(SensorRecord& record) -> std::optional<ImuReading>
  {
    if constexpr (HasMountedImu<Plant>) {
      if (not record.imu_sample) {
        sample_imu();
        record.imu_sample = imu_sample_;
        record.imu_motion = imu_motion_;
      }
      return with_deviations(record.imu_motion, record.time);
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
      YawAccelerationFilter{ config_.yaw_acceleration_time_constant }.deviation(config_.noise.yaw_rate, physics_dt_));
    return reading;
  }

  // The IMU reading of base_link from the raw readings that arrived: the wheel speed gives the motion for the tilt
  // filter, compared with the latest estimate. Nothing before the first reading.
  [[nodiscard]] auto measure_raw_imu(const std::optional<Reading>& wheel_speed) -> std::optional<ImuReading>
  {
    if (wheel_speed) { wheel_motion_.add(*wheel_speed); }
    const auto samples = imu_unit_->arrived(time());
    if (silent(VehicleSensor::imu)) { return std::nullopt; }
    for (const auto& sample : samples) {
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
    // A silent sensor's samples are taken too, so that none waits for its return.
    auto reading = wheel_sensor_ ? wheel_sensor_->latest(time()) : measure_wheel_speed(record);
    if (silent(VehicleSensor::wheel_speed)) { return std::nullopt; }
    if (not wheel_sensor_) { return reading; }
    if (reading and std::abs(reading->value) < config_.sensors.wheel_speed.min_speed) { return std::nullopt; }
    if (reading) { reading->scale_deviation = control::scale_deviation(config_.sensors.wheel_speed, reading->value); }
    return reading;
  }

  [[nodiscard]] auto silent(VehicleSensor sensor) const -> bool { return config_.silent_sensors.contains(sensor); }

  // The newest reading of the compass, which the sensor set must have. Empty before the first one, and while the
  // compass is silent.
  [[nodiscard]] auto read_compass() -> std::optional<Reading>
  {
    const auto reading = compass_->latest(time());
    return silent(VehicleSensor::compass) ? std::nullopt : reading;
  }

  // The heading for the latest-value adapter: the compass, which states the error of its drive coupling too, or the
  // measured yaw. Empty before the first compass reading.
  [[nodiscard]] auto read_heading(const VehicleState& measured, double measured_at) -> std::optional<Reading>
  {
    if (not compass_) {
      return Reading{ .value = measured.yaw, .standard_deviation = config_.noise.yaw, .measured_at = measured_at };
    }
    auto heading = read_compass();
    if (heading) {
      heading->standard_deviation = std::hypot(heading->standard_deviation, config_.sensors.compass.drive_coupling);
    }
    return heading;
  }

  // The turn: the true position of the actuator for the truth provider, the steering sensor's reading with a sensor
  // set, and none without a steering sensor.
  [[nodiscard]] auto read_turn(const SensorRecord& record) -> std::optional<Reading>
  {
    std::optional<Reading> reading;
    if (config_.sensors.ground_truth) {
      reading = Reading{ .value = record.turn, .standard_deviation = 0.0, .measured_at = record.time };
    } else if (steering_sensor_) {
      reading = steering_sensor_->latest(time());
    }
    return silent(VehicleSensor::steering) ? std::nullopt : reading;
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
    motion_tracker_.reset();
    if (config_.sensors.ground_truth or config_.sensors.imu.timing.rate <= 0.0) { return; }
    if constexpr (not over_mavlink and HasMountedImu<Plant>) {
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

  // The state estimator when the sensor set has an IMU, a GNSS receiver and a compass. It starts on a vehicle at rest,
  // so the brakes hold the vehicle until the first command. Call it after the sensors start.
  void start_estimator()
  {
    estimator_.reset();
    estimator_cpu_ms_.reset();
    filter_estimate_.reset();
    filter_was_silent_ = false;
    estimate_switch_ = control::EstimateSwitch{ config_.estimate_switch };
    autopilot_filter_.reset();
    runtime_.restart_estimate();
    // The runtime gives no command until it has an estimate again, and that is no fault.
    if constexpr (drives_actuators) {
      if (gate_) { gate_->reset(); }
    }
    if (not imu_unit_ or not gnss_ or not compass_) { return; }
    auto params =
      estimation::state_estimator_params(
        config_.sensors, config_.imu_mount, config_.gnss_antenna, config_.suspension, config_.slip);
    params.turn_time_constant = config_.yaw_acceleration_time_constant;
    params.filter.tuning = config_.filter_tuning;
    estimator_.emplace(params);
    constexpr std::uint32_t autopilot_seed_offset{ 6000 };
    autopilot_filter_.emplace(config_.sensors, config_.seed + autopilot_seed_offset);
    drive_command_ = {};
    if constexpr (std::same_as<typename Drive::Command, control::DriveCommand>) {
      drive_command_.acceleration = -config_.full_drive;
    }
    commands_in_flight_.clear();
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
    const auto& target = runtime_.reference().points.front();
    errors_ = TrackingErrors{ .lateral = mission_ ? mission_->lateral_error() - guidance().status().shift : 0.0,
      .heading = wrap_angle(state.yaw - target.yaw),
      .speed = state.speed - target.speed };
  }

  SimulationConfig config_;
  double physics_dt_;
  Plant plant_;
  ControlRuntime<Controller, Ground, Drive> runtime_;
  Link link_;
  std::optional<Gate> gate_;
  bool controller_silent_{ false };
  AutopilotFilterHealth autopilot_health_;// over MAVLink
  double wheel_distance_{};
  std::mt19937 random_;
  control::MountedImuFilter imu_filter_;
  ImuReading imu_motion_{};
  std::optional<MountedImuReading> imu_sample_;
  std::optional<GnssReceiver> gnss_;
  control::LatestValueAdapter gnss_adapter_;
  std::optional<ImuUnit> imu_unit_;
  std::optional<control::RawImuAdapter> raw_imu_;
  std::optional<ImuReading> raw_imu_reading_;
  std::optional<StateEstimate> last_estimate_;// for the wheel speed's motion
  control::WheelSpeedMotion wheel_motion_;
  BodyAttitude body_attitude_;
  BodyMotionTracker motion_tracker_;
  BodyMotion motion_;// the true motion that the GNSS receiver, the raw IMU unit and the compass read
  std::optional<ScalarSensor> wheel_sensor_;
  std::optional<ScalarSensor> compass_;
  std::optional<ScalarSensor> steering_sensor_;
  std::optional<estimation::StateEstimator> estimator_;
  std::optional<double> estimator_cpu_ms_;
  std::optional<StateEstimate> filter_estimate_;// the last one of estimator_
  bool filter_was_silent_{ false };
  std::optional<AutopilotFilter> autopilot_filter_;// the backup of estimator_
  control::EstimateSwitch estimate_switch_;
  std::optional<WaypointMission> mission_;
  control::WaypointLog score_log_;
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
  std::shared_ptr<control::FrameTransform> odom_on_ground_{ std::make_shared<control::FrameTransform>() };
  std::int64_t step_count_{ 0 };
  std::optional<std::int64_t> last_control_step_;
  std::optional<double> last_control_time_;
  std::int64_t step_at_step_change_{ 0 };
  double time_at_step_change_{ 0.0 };
};

}// namespace sim
