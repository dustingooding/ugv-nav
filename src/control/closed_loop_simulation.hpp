#pragma once

#include <algorithm>
#include <cmath>
#include <concepts>
#include <cstdint>
#include <functional>
#include <optional>
#include <random>
#include <utility>
#include <vector>

#include "control/angles.hpp"
#include "control/drive_interface.hpp"
#include "control/impasse_monitor.hpp"
#include "control/imu_mount.hpp"
#include "control/recovery_governor.hpp"
#include "control/reference.hpp"
#include "control/tracking_controller.hpp"
#include "control/vehicle_plant.hpp"
#include "control/waypoint_mission.hpp"

namespace control {

struct MeasurementNoise
{
  double position{ 0.0 };
  double yaw{ 0.0 };
  double speed{ 0.0 };
  double acceleration{ 0.0 };// IMU acceleration [m/s²]
  double yaw_rate{ 0.0 };// gyro [rad/s]
  double wheel_speed{ 0.0 };// wheel-speed sensors or track encoders [m/s]
  double drive{ 0.0 };// drive torque sensors, as force per unit mass [m/s²]
};

struct SimulationConfig
{
  double physics_dt{ 0.01 };
  double control_period{ 0.05 };
  SpeedProfileParams speed_profile{};
  double waypoint_tolerance{ 1.0 };
  MeasurementNoise noise{};
  // [m/s²] The tolerance that the drive torque sensors state for their reading. Empty when the vehicle has no such
  // sensor.
  std::optional<double> drive_sensor_tolerance{ 0.05 };
  std::uint32_t seed{ 7 };
  // Recovery governor: past this cross-track error [m], the speed reference decreases to recovery_speed_floor. Thus a
  // vehicle that slid off its path (for example on ice) slows and rejoins. It does not chase a reference that jumps.
  double recovery_distance{ 4.0 };
  double recovery_speed_floor{ 0.15 };// fraction of the profiled speed at full cross-track error
  // The measurement path's own copy of the IMU mount pose in base_link. It takes the IMU reading to base_link.
  Eigen::Isometry3d imu_mount{ Eigen::Isometry3d::Identity() };
  // [s] Filter of the gyro derivative (see YawAccelerationFilter). The filter runs at the IMU rate, every physics step.
  double yaw_acceleration_time_constant{ 0.03 };
  // What makes evidence that the vehicle cannot make its route (see ImpasseMonitor). The closed loop only reports it.
  ImpasseMonitorParams impasse{};
};

// Impasse evidence from the drive, and the planner's verdict on the rest of the route from there. The planner judges
// the route on its map, within the grip that the vehicle learned (see Course::impasse_from). It judges only when it
// knows the ground.
struct ImpasseReport
{
  ImpasseEvidence evidence;
  bool route_judged{ false };
  std::optional<Impasse> route_impasse{};// where the vehicle stops on the rest of the route, when it does
};

enum class GuidanceMode { heading_speed, waypoints };

struct TrackingErrors
{
  double lateral{};
  double heading{};
  double speed{};
};

// Plant, controller, drive interface and guidance. The controller and the drive interface run every control period,
// with zero-order hold. The plant integrates every physics step. Any VehiclePlant, TrackingController and
// DriveInterface can be injected.
template<typename Plant, TrackingController Controller, DriveInterface Drive = DirectDrive>
  requires VehiclePlant<Plant, typename Drive::Command>
class ClosedLoopSimulation
{
public:
  ClosedLoopSimulation(SimulationConfig config, Plant plant, Controller controller, Drive drive = {})
    : config_{ config }, plant_{ std::move(plant) }, controller_{ std::move(controller) }, drive_{ std::move(drive) },
      random_{ config.seed }, yaw_acceleration_{ config.yaw_acceleration_time_constant }, impasse_{ config.impasse },
      recovery_{ recovery_params(config) }
  {}

  void step()
  {
    if (step_count_ % control_interval_steps() == 0) { run_controller(); }
    plant_.step(drive_command_, config_.physics_dt);
    sample_imu();
    ++step_count_;
    if (mission_) { mission_->update(plant_.state(), time()); }
  }

  void reset(const VehicleState& state)
  {
    plant_.reset(state);
    controller_.reset();
    drive_.reset();
    command_ = {};
    drive_command_ = {};
    step_count_ = 0;
    last_control_step_.reset();
    last_output_ = {};
    yaw_acceleration_.reset();
    yaw_acceleration_estimate_ = 0.0;
    imu_sample_.reset();
    impasse_.reset();
    impasse_reports_.clear();
    recovery_.reset();
    if (mission_) {
      // Copy the course first: emplace destroys the current mission and its course before it constructs the new one.
      auto course = mission_->course();
      mission_.emplace(std::move(course), config_.waypoint_tolerance);
      mission_->update(plant_.state(), time());
    }
  }

  void command_heading_speed(const HeadingSpeedCommand& command)
  {
    heading_command_ = command;
    mode_ = GuidanceMode::heading_speed;
    mission_.reset();
  }

  // Throws std::invalid_argument when there are fewer than two distinct waypoints.
  void follow_waypoints(std::vector<Waypoint> waypoints, PathClosure closure)
  {
    mission_.emplace(Course{ std::move(waypoints), closure, config_.speed_profile }, config_.waypoint_tolerance);
    mission_->update(plant_.state(), time());
    mode_ = GuidanceMode::waypoints;
    controller_.reset();
    impasse_.reset();
    impasse_reports_.clear();
    recovery_.reset();
  }

  void disturb(double lateral_offset, double yaw_offset) { plant_.displace(lateral_offset, yaw_offset); }

  void set_config(const SimulationConfig& config)
  {
    const bool profile_changed = config.speed_profile != config_.speed_profile;
    if (config.yaw_acceleration_time_constant != config_.yaw_acceleration_time_constant) {
      yaw_acceleration_ = YawAccelerationFilter{ config.yaw_acceleration_time_constant };
    }
    if (config.impasse != config_.impasse) { impasse_ = ImpasseMonitor{ config.impasse }; }
    if (recovery_params(config) != recovery_params(config_)) { recovery_ = RecoveryGovernor{ recovery_params(config) }; }
    config_ = config;
    if (mission_) {
      mission_->set_tolerance(config.waypoint_tolerance);
      if (profile_changed) { mission_->set_speed_profile(config.speed_profile); }
    }
  }

  [[nodiscard]] auto time() const -> double { return static_cast<double>(step_count_) * config_.physics_dt; }
  [[nodiscard]] auto config() const -> const SimulationConfig& { return config_; }
  [[nodiscard]] auto controller() -> Controller& { return controller_; }
  [[nodiscard]] auto controller() const -> const Controller& { return controller_; }
  [[nodiscard]] auto plant() -> Plant& { return plant_; }
  [[nodiscard]] auto plant() const -> const Plant& { return plant_; }
  [[nodiscard]] auto drive() -> Drive& { return drive_; }
  [[nodiscard]] auto drive() const -> const Drive& { return drive_; }
  [[nodiscard]] auto drive_command() const -> const typename Drive::Command& { return drive_command_; }
  [[nodiscard]] auto command() const -> const ControlInput& { return command_; }
  [[nodiscard]] auto last_output() const -> const ControllerOutput& { return last_output_; }
  [[nodiscard]] auto reference() const -> const ReferenceTrajectory& { return reference_; }
  [[nodiscard]] auto mission() const -> const std::optional<WaypointMission>& { return mission_; }
  [[nodiscard]] auto mode() const -> GuidanceMode { return mode_; }
  [[nodiscard]] auto heading_command() const -> const HeadingSpeedCommand& { return heading_command_; }
  [[nodiscard]] auto errors() const -> const TrackingErrors& { return errors_; }
  [[nodiscard]] auto impasse_reports() const -> const std::vector<ImpasseReport>& { return impasse_reports_; }

  // Optional callback that runs at each control cycle before the controller solves. It receives the controller, the
  // plant and the measured state. It gives the controller conditions that it can measure locally (for example the IMU
  // grade), and no terrain map.
  using ControlHook = std::function<void(Controller&, const Plant&, const VehicleState&)>;
  void set_control_hook(ControlHook hook) { control_hook_ = std::move(hook); }

private:
  [[nodiscard]] auto control_interval_steps() const -> std::int64_t
  {
    return std::max<std::int64_t>(1, std::llround(config_.control_period / config_.physics_dt));
  }

  void run_controller()
  {
    const auto measured = measure();
    if (control_hook_) { control_hook_(controller_, plant_, measured); }
    reference_ = build_reference(measured);

    const double elapsed = last_control_step_
                             ? static_cast<double>(step_count_ - *last_control_step_) * config_.physics_dt
                             : config_.control_period;
    last_control_step_ = step_count_;

    const auto imu = measure_imu();
    last_output_ = controller_.compute(ControlRequest{ .state = measured,
      .reference = reference_,
      .previous_command = command_,
      .elapsed = elapsed,
      .imu = imu,
      .measured_turn = plant_.actuators().turn,
      .wheel_speed = measure_wheel_speed(),
      .drive = measure_drive() });
    command_ = last_output_.command;
    drive_command_ = drive_.command(
      { .output = last_output_, .measured = measured, .plan_step = controller_.step_dt(), .period = elapsed });
    update_errors();
    watch_for_impasse(measured, imu);
  }

  // Gives the impasse monitor what the closed loop measured in this cycle, while it follows a path.
  void watch_for_impasse(const VehicleState& measured, const std::optional<ImuReading>& imu)
  {
    if (mode_ != GuidanceMode::waypoints or not mission_) { return; }
    const auto& path = mission_->course().path();
    const auto nearest = path.sample(mission_->progress());
    const double cross_track = std::hypot(measured.x - nearest.x, measured.y - nearest.y);
    double asked_speed = 0.0;
    for (const auto& point : reference_.points) { asked_speed = std::max(asked_speed, point.speed); }
    const double grade = imu and imu->normal_gravity > 0.0 ? -imu->longitudinal_gravity / imu->normal_gravity : 0.0;
    const auto evidence = impasse_.observe({ .time = time(),
      .traveled = mission_->traveled(),
      .cross_track = cross_track,
      .asked_speed = asked_speed,
      .at_speed_floor = recovery_.at_floor(),
      .grade = grade,
      .learned_grip = learned_grip(),
      .learned_resistance = learned_resistance() });
    if (evidence) { impasse_reports_.push_back(judge_route(*evidence)); }
  }

  // The planner's verdict on the rest of the route from the vehicle's progress, within the grip in the evidence.
  [[nodiscard]] auto judge_route(const ImpasseEvidence& evidence) const -> ImpasseReport
  {
    const auto& course = mission_->course();
    if (not course.profile().ground) { return { .evidence = evidence }; }
    return { .evidence = evidence,
      .route_judged = true,
      .route_impasse = course.impasse_from(
        mission_->progress(), { .grip = evidence.learned_grip, .resistance = evidence.learned_resistance }) };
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

  // The surface speed of the driven wheels or tracks, when the plant senses it.
  [[nodiscard]] auto measure_wheel_speed() -> std::optional<double>
  {
    if constexpr (requires { plant_.wheel_speed(); }) {
      double reading = plant_.wheel_speed();
      add_noise(reading, config_.noise.wheel_speed);
      return reading;
    } else {
      return std::nullopt;
    }
  }

  // The drive that the motors of the plant apply, with the tolerance of the sensors, when the plant senses it. A plant
  // with a motor for each track gives the reading of each motor, and the drive is their sum.
  [[nodiscard]] auto measure_drive() -> std::optional<DriveMeasurement>
  {
    if constexpr (requires { plant_.applied_drive(); }) {
      if (not config_.drive_sensor_tolerance) { return std::nullopt; }
      if constexpr (requires { plant_.applied_track_drives(); }) {
        auto tracks = plant_.applied_track_drives();
        add_noise(tracks.left, config_.noise.drive);
        add_noise(tracks.right, config_.noise.drive);
        return DriveMeasurement{ .value = tracks.left + tracks.right, .tolerance = *config_.drive_sensor_tolerance, .tracks = tracks };
      } else {
        double reading = plant_.applied_drive();
        add_noise(reading, config_.noise.drive);
        return DriveMeasurement{ .value = reading, .tolerance = *config_.drive_sensor_tolerance };
      }
    } else {
      return std::nullopt;
    }
  }

  // An IMU at a mount samples every physics step, in its own axes, with its noise there. The yaw acceleration filter
  // runs on each sample.
  void sample_imu()
  {
    if constexpr (requires { plant_.imu(); }) {
      if constexpr (std::same_as<decltype(plant_.imu()), MountedImuReading>) {
        auto reading = plant_.imu();
        for (int axis = 0; axis < 3; ++axis) {
          add_noise(reading.acceleration[axis], config_.noise.acceleration);
          add_noise(reading.angular_rate[axis], config_.noise.yaw_rate);
        }
        const double yaw_rate = (config_.imu_mount.linear() * reading.angular_rate).z();
        yaw_acceleration_estimate_ = yaw_acceleration_.update(yaw_rate, config_.physics_dt);
        imu_sample_ = reading;
      }
    }
  }

  // The inertial measurement of the plant, when it has an IMU, as the motion of base_link. For an IMU at a mount, the
  // measurement path turns the latest sample into the axes of base_link and removes the lever arm of the mount, with
  // the filtered yaw acceleration.
  [[nodiscard]] auto measure_imu() -> std::optional<ImuReading>
  {
    if constexpr (requires { plant_.imu(); }) {
      if constexpr (std::same_as<decltype(plant_.imu()), MountedImuReading>) {
        if (not imu_sample_) { sample_imu(); }
        return to_base_link(*imu_sample_, config_.imu_mount, yaw_acceleration_estimate_);
      } else {
        auto reading = plant_.imu();
        add_noise(reading.longitudinal_acceleration, config_.noise.acceleration);
        add_noise(reading.lateral_acceleration, config_.noise.acceleration);
        add_noise(reading.yaw_rate, config_.noise.yaw_rate);
        return reading;
      }
    } else {
      return std::nullopt;
    }
  }

  void add_noise(double& value, double standard_deviation)
  {
    if (standard_deviation > 0.0) { value += std::normal_distribution<double>{ 0.0, standard_deviation }(random_); }
  }

  [[nodiscard]] auto measure() -> VehicleState
  {
    auto measured = plant_.state();
    add_noise(measured.x, config_.noise.position);
    add_noise(measured.y, config_.noise.position);
    add_noise(measured.yaw, config_.noise.yaw);
    add_noise(measured.speed, config_.noise.speed);
    return measured;
  }

  [[nodiscard]] auto build_reference(const VehicleState& measured) -> ReferenceTrajectory
  {
    const int steps = controller_.horizon_steps();
    const double dt = controller_.step_dt();
    if (mode_ == GuidanceMode::waypoints and mission_) {
      constexpr double projection_window = 5.0;
      const auto& course = mission_->course();
      const double start = course.path().project(measured.x, measured.y, mission_->progress(), projection_window);
      const auto nearest = course.path().sample(start);
      const VehicleCondition condition{ .measured_speed = measured.speed,
        .speed_scale = recovery_.govern(std::hypot(measured.x - nearest.x, measured.y - nearest.y)),
        .learned_grip = learned_grip() };
      const double turning_radius = course.profile().turning_radius;
      if (turning_radius > 0.0 and facing_away_from_path(measured, nearest)) {
        return course.rejoining_reference(
          { .x = measured.x, .y = measured.y, .yaw = measured.yaw }, start, turning_radius, steps, dt, condition);
      }
      return course.reference_from(start, steps, dt, condition);
    }
    recovery_.reset();
    return make_heading_reference(measured, heading_command_, steps, dt);
  }

  // True when the vehicle is past the cross-track deadband and heads away from the nearest point of the path. Then
  // forward driving takes the vehicle farther off, and a reference that starts at that point gives it no better choice
  // than to stand still.
  [[nodiscard]] static auto facing_away_from_path(const VehicleState& measured, const PathPoint& nearest) -> bool
  {
    const double to_path_x = nearest.x - measured.x;
    const double to_path_y = nearest.y - measured.y;
    const bool off_path = std::hypot(to_path_x, to_path_y) > cross_track_deadband;
    return off_path and std::cos(measured.yaw) * to_path_x + std::sin(measured.yaw) * to_path_y < 0.0;
  }

  [[nodiscard]] static auto recovery_params(const SimulationConfig& config) -> RecoveryGovernorParams
  {
    return { .deadband = cross_track_deadband,
      .distance = config.recovery_distance,
      .speed_floor = config.recovery_speed_floor };
  }

  void update_errors()
  {
    const auto& state = plant_.state();
    const auto& target = reference_.points.front();
    errors_ = TrackingErrors{ .lateral = mission_ ? mission_->lateral_error() : 0.0,
      .heading = wrap_angle(state.yaw - target.yaw),
      .speed = state.speed - target.speed };
  }

  static constexpr double cross_track_deadband = 1.0;// [m] a vehicle within this distance of the path is on it

  SimulationConfig config_;
  Plant plant_;
  Controller controller_;
  Drive drive_;
  std::mt19937 random_;
  YawAccelerationFilter yaw_acceleration_;
  double yaw_acceleration_estimate_{};
  std::optional<MountedImuReading> imu_sample_;
  GuidanceMode mode_{ GuidanceMode::heading_speed };
  HeadingSpeedCommand heading_command_{};
  std::optional<WaypointMission> mission_;
  ReferenceTrajectory reference_;
  ControllerOutput last_output_;
  ControlInput command_{};
  typename Drive::Command drive_command_{};
  TrackingErrors errors_{};
  ImpasseMonitor impasse_;
  std::vector<ImpasseReport> impasse_reports_;
  RecoveryGovernor recovery_;
  std::int64_t step_count_{ 0 };
  std::optional<std::int64_t> last_control_step_;
  ControlHook control_hook_;
};

}// namespace control
