#pragma once

#include <concepts>
#include <numbers>
#include <optional>
#include <utility>

#include "control/drive_command.hpp"
#include "control/guided_drive.hpp"
#include "sim/ackermann_plant.hpp"
#include "sim/body_motion.hpp"
#include "sim/travel_limits.hpp"
#include "sim/vehicle_plant.hpp"

namespace sim {

using control::DriveCommand;
using control::GuidedCommand;

// The gains of one loop of the autopilot, in the form of the ArduPilot AC_PID: the error goes through a low-pass
// filter, and the output is P + I on the filtered error plus FF times the target.
struct AutopilotLoopGains
{
  double p{ 0.2 };
  double i{ 0.2 };
  double ff{ 0.0 };
  double imax{ 1.0 };// the largest magnitude of the I term
  double error_filter{ 10.0 };// [Hz] cutoff of the error filter
};

// The settings of the ArduRover attitude controller (AR_AttitudeControl) that a guided command passes through. The
// defaults are those of ArduRover. They are start values for system identification.
struct AutopilotParams
{
  double loop_period{ 0.02 };// [s]
  // Speed loop (ATC_SPEED_*): its output is the throttle, from -1 (full brake) to 1 (full drive).
  AutopilotLoopGains speed{};
  double acceleration_max{ 1.0 };// [m/s²] ATC_ACCEL_MAX: the most that the speed target changes per second
  double deceleration_max{ 0.0 };// [m/s²] ATC_DECEL_MAX: the same when the target slows; zero uses acceleration_max
  // CRUISE_SPEED and CRUISE_THROTTLE: the throttle that holds the cruise speed. The throttle feedforward is the speed
  // target times their ratio. Zero in either turns it off.
  double cruise_speed{ 0.0 };// [m/s]
  double cruise_throttle{ 0.0 };
  // Yaw-rate loop (ATC_STR_RAT_*): its output is the steering, from -1 to 1 (full lock).
  AutopilotLoopGains steering{ .ff = 0.2 };
  double turn_rate_max{ 120.0 * std::numbers::pi / 180.0 };// [rad/s] ATC_STR_RAT_MAX
  double turn_acceleration_max{ 120.0 * std::numbers::pi / 180.0 };// [rad/s²] ATC_STR_ACC_MAX
  double turn_max_g{ 0.6 };// ATC_TURN_MAX_G: the yaw-rate target stays within this lateral acceleration
  // [s] GUID_TIMEOUT: after a target arrived, a guided rover stops when no target arrives for this time.
  double guided_timeout{ 3.0 };
  // [m/s] ATC_STOP_SPEED: with no speed as its target, the autopilot gives a neutral throttle from this speed down. Zero:
  // the speed loop goes on at rest. ArduRover has 0.1 m/s.
  double stop_speed{ 0.0 };
  // The motor controller of the vehicle takes a negative throttle as a brake at first. It drives backward only after a
  // brake and then a neutral throttle, as the "forward, brake, reverse" setting of a hobby motor controller does. ArduRover
  // does not know of it: the vehicle then stands when it did not brake to its stop.
  bool brakes_before_reverse{ false };
};

// The autopilot settings that the owner of the vehicle sets for it. The cruise throttle holds the cruise speed against
// the road load on flat ground. The steering feedforward gives the yaw rate of a kinematic turn at the cruise speed.
// The acceleration limits are those of the drive. The loop gains keep the ArduRover defaults.
auto tuned_autopilot(const AckermannPlantParams& plant, double cruise_speed) -> AutopilotParams;

// One loop of the autopilot (see AutopilotLoopGains). The I term does not grow while the output is at its limit.
class AutopilotLoop
{
public:
  explicit AutopilotLoop(AutopilotLoopGains gains) : gains_{ gains } {}
  void set_gains(const AutopilotLoopGains& gains) { gains_ = gains; }

  auto update(double target, double measured, double dt, bool output_limited) -> double;
  void reset();

private:
  AutopilotLoopGains gains_;
  std::optional<double> filtered_error_;
  double integral_{};
};

// What the outputs of the autopilot mean for the vehicle: full throttle, full brake and full lock.
struct ActuatorLimits
{
  LongitudinalLimits longitudinal{};
  SteeringLimits steering{};
};

// The ArduRover attitude controller in guided mode. It takes a speed and a yaw rate. The speed stays within the cruise
// speed (ArduRover's default speed), when one is set. After the first target arrives (command_arrived), the autopilot
// stops the vehicle when no target arrives for the guided timeout. At each loop period the autopilot moves its speed
// target toward the command within its acceleration limits, and its yaw-rate target within its turn limits. Its loops
// give the throttle and the steering from the ground speed and the yaw rate, which the vehicle measures itself. The
// throttle and the steering hold between loop periods.
// A negative speed drives the vehicle backward. The throttle has the sign of its force on the body: in reverse, a negative
// throttle drives and a positive one brakes. In reverse gear, the steering changes its sign while the vehicle moves
// backward, because the wheels then turn the body the other way.
class Autopilot
{
public:
  explicit Autopilot(const AutopilotParams& params);

  // The input of the vehicle for the next `dt` [s], from its state now.
  auto step(const GuidedCommand& received, const VehicleState& state, const ActuatorLimits& limits, double dt) -> DriveCommand;
  // A new target arrived from the companion computer.
  void command_arrived() { time_since_target_ = 0.0; }
  void reset(const VehicleState& state);
  // New settings of the autopilot. The loops keep their state.
  void set_params(const AutopilotParams& params);

  [[nodiscard]] auto params() const -> const AutopilotParams& { return params_; }
  // [m/s] The speed target after the acceleration limits. Empty before the loops ran.
  [[nodiscard]] auto desired_speed() const -> const std::optional<double>& { return desired_speed_; }
  // [rad/s] The yaw-rate target after the turn limits.
  [[nodiscard]] auto desired_turn_rate() const -> double { return desired_turn_rate_.value_or(0.0); }
  // The throttle and the steering command that the vehicle applies now, from -1 to 1.
  [[nodiscard]] auto throttle() const -> double { return throttle_; }
  [[nodiscard]] auto steering() const -> double { return steering_; }
  // True when no target arrived for the guided timeout, so the autopilot stops the vehicle.
  [[nodiscard]] auto target_timed_out() const -> bool
  {
    return time_since_target_ and *time_since_target_ > params_.guided_timeout;
  }

private:
  void run_loops(const GuidedCommand& command, const VehicleState& state, double dt);
  void update_throttle(double commanded_speed, double speed, double dt);
  void update_steering(double commanded_turn_rate, double speed, double dt);
  void update_gear(double speed);
  [[nodiscard]] auto wanted_gear() const -> TravelDirection;
  void update_motor_controller();

  AutopilotParams params_;
  AutopilotLoop speed_loop_;
  AutopilotLoop steering_loop_;
  std::optional<double> desired_speed_;
  std::optional<double> desired_turn_rate_;
  std::optional<double> time_since_loops_;
  std::optional<double> time_since_target_;
  double yaw_at_loops_{};
  double measured_turn_rate_{};
  double throttle_{};
  double steering_output_{};// of the yaw-rate loop
  double steering_{};// with the sign of the travel
  bool stopped_{ false };// at the stop speed, until the next target with a speed
  TravelDirection gear_{ TravelDirection::forward };
  // How far a motor controller is that brakes before it reverses.
  enum class BrakeFirst { drove_forward, braked, reverses };
  BrakeFirst motor_controller_{ BrakeFirst::drove_forward };
};

// An Ackermann vehicle that an autopilot can drive.
template<typename Vehicle>
concept AutopilotVehicle = VehiclePlant<Vehicle> and HasVehicleSensors<Vehicle> and requires(const Vehicle& vehicle) {
  { vehicle.params() } -> std::convertible_to<const AckermannPlantParams&>;
};

// An Ackermann vehicle behind an ArduRover autopilot (see Autopilot). The plant has no driver aids: the autopilot sees
// slip only in the ground speed and the yaw rate.
template<AutopilotVehicle Vehicle> class AutopilotPlant
{
public:
  AutopilotPlant(Vehicle vehicle, const AutopilotParams& params) : vehicle_{ std::move(vehicle) }, autopilot_{ params }
  {
    reset(vehicle_.state());
  }

  void step(const GuidedCommand& command, double dt)
  {
    const auto& params = vehicle_.params();
    const ActuatorLimits limits{ .longitudinal = params.longitudinal, .steering = params.steering };
    vehicle_.step(autopilot_.step(command, state(), limits, dt), dt);
  }
  void command_arrived() { autopilot_.command_arrived(); }
  void reset(const VehicleState& state)
  {
    vehicle_.reset(state);
    autopilot_.reset(state);
  }
  void displace(double lateral_offset, double yaw_offset) { vehicle_.displace(lateral_offset, yaw_offset); }
  void set_params(const AutopilotParams& params) { autopilot_.set_params(params); }
  void set_terrain(Terrain terrain) { vehicle_.set_terrain(std::move(terrain)); }
  void extend_terrain(Terrain terrain) { vehicle_.extend_terrain(std::move(terrain)); }
  void set_surface(SurfaceField surface) { vehicle_.set_surface(std::move(surface)); }

  [[nodiscard]] auto state() const -> const VehicleState& { return vehicle_.state(); }
  [[nodiscard]] auto travel_direction() const -> TravelDirection
    requires HasTravelDirection<Vehicle>
  {
    return vehicle_.travel_direction();
  }
  [[nodiscard]] auto actuators() const -> const ControlInput& { return vehicle_.actuators(); }
  [[nodiscard]] auto imu() const -> MountedImuReading { return vehicle_.imu(); }
  [[nodiscard]] auto wheel_speed() const -> double { return vehicle_.wheel_speed(); }
  [[nodiscard]] auto applied_drive() const -> double { return vehicle_.applied_drive(); }
  [[nodiscard]] auto lateral_slip() const -> double { return vehicle_.lateral_slip(); }
  [[nodiscard]] auto terrain() const -> const Terrain& { return vehicle_.terrain(); }
  [[nodiscard]] auto surface() const -> const SurfaceField& { return vehicle_.surface(); }
  [[nodiscard]] auto body_motion() const -> BodyMotion
    requires HasBodyMotion<Vehicle>
  {
    return vehicle_.body_motion();
  }

  [[nodiscard]] auto vehicle() -> Vehicle& { return vehicle_; }
  [[nodiscard]] auto vehicle() const -> const Vehicle& { return vehicle_; }
  [[nodiscard]] auto params() const -> const AutopilotParams& { return autopilot_.params(); }
  // [m/s] The speed target of the autopilot after its acceleration limits.
  [[nodiscard]] auto desired_speed() const -> double { return autopilot_.desired_speed().value_or(state().speed); }
  // [rad/s] The yaw-rate target of the autopilot after its turn limits.
  [[nodiscard]] auto desired_turn_rate() const -> double { return autopilot_.desired_turn_rate(); }
  // The throttle and the steering command that the vehicle applies now, from -1 to 1.
  [[nodiscard]] auto throttle() const -> double { return autopilot_.throttle(); }
  [[nodiscard]] auto steering() const -> double { return autopilot_.steering(); }
  [[nodiscard]] auto target_timed_out() const -> bool { return autopilot_.target_timed_out(); }

private:
  Vehicle vehicle_;
  Autopilot autopilot_;
};

static_assert(VehiclePlant<AutopilotPlant<AckermannPlant>, GuidedCommand>);
static_assert(HasVehicleSensors<AutopilotPlant<AckermannPlant>>);
static_assert(HasAutopilot<AutopilotPlant<AckermannPlant>>);

}// namespace sim
