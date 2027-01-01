#pragma once

#include <concepts>
#include <limits>
#include <optional>
#include <utility>

#include "control/ackermann_model.hpp"
#include "control/axle_grip.hpp"
#include "control/control_cycle_input.hpp"
#include "control/disturbance_estimator.hpp"
#include "control/drive_command.hpp"
#include "control/grip_estimator.hpp"
#include "control/ground_estimate.hpp"
#include "control/motion_model.hpp"
#include "control/reading_history.hpp"
#include "control/side_grip.hpp"
#include "control/skid_steer_model.hpp"
#include "control/slip_angle.hpp"
#include "control/terrain_aware_model.hpp"
#include "control/turn_response.hpp"

namespace control {

// Learns the ground under the vehicle at each control cycle, from the readings of the cycle and the command before it.
template<typename Estimator>
concept LearnsGround =
  requires(Estimator estimator, const Estimator& learned, const ControlCycleInput& input, const ControlInput& command) {
    estimator.update(input, command);
    estimator.set_braking_need(BrakingNeed::urgent);
    estimator.reset();
    estimator.forget_last_cycle();
    { learned.estimate() } -> std::same_as<GroundEstimate>;
  };

// The estimator of a vehicle that learns nothing of the ground.
struct NoGroundEstimator
{
  void update(const ControlCycleInput&, const ControlInput&) {}
  void set_braking_need(BrakingNeed) {}
  void reset() {}
  void forget_last_cycle() {}
  [[nodiscard]] auto estimate() const -> GroundEstimate { return {}; }
};
static_assert(LearnsGround<NoGroundEstimator>);

struct GroundEstimatorConfig
{
  // What the drive and the brakes can give, and the highest speed. The estimator limits the command and the measured
  // speed to them.
  LongitudinalLimits longitudinal{};
  // The estimator's own copy of the axle layout. With it, the slip of a steered and driven axle counts only while the
  // axle drives harder than it corners.
  std::optional<AxleGripLayout> axle_grip;
  // Low-pass time constant of the unmodeled-load estimate (offset-free speed tracking). A value <= 0 disables it.
  double disturbance_time_constant{ 0.5 };
  // The grip that the estimator learns from the accelerometer. The default nominal grip is infinite: no friction circle.
  GripEstimatorParams grip{};
  // The estimator's own copy of the side layout. With it, the grip reading takes the force of the side that works
  // hardest (see hardest_side_force): in a turn the outer side also works against the scrub of the inner side, so
  // it reaches its grip first.
  std::optional<SideGripLayout> side_grip;
  // The drive holds a wheel or side speed, not a torque. Then the ground force can be more than the commanded drive
  // while the sides catch up to their speed, so the grip reading takes the drive from the IMU alone.
  bool speed_driven{ false };
  // Learns the fraction of the commanded yaw rate that the body turns, for the prediction (see
  // TurnResponseEstimator). Sides that slip turn less than the difference of their speeds. The default disables it.
  TurnResponseParams turn_response{};
  // [m/s²] Tolerance of the inferred drive (IMU acceleration minus the modeled and learned road load). The estimator
  // uses it when no drive sensor is available. The default is infinite, so the slip is read only against a measured
  // drive. Reasons: an unmodeled load (mud) can put the inferred drive off by more than the drive until the load is
  // learned, and the learned load also includes actuator lag.
  double inferred_drive_tolerance{ std::numeric_limits<double>::infinity() };
  // The rotating mass of the driven wheels and the drivetrain, as a fraction of the vehicle mass. While the vehicle
  // accelerates, this part of a measured drive turns the wheels faster, and the tires do not pass it. The default is for
  // a drive reading without that part, as that of a simulated plant whose wheels spin up only when they slip.
  double wheel_inertia_ratio{ 0.0 };
  // The rolling resistance slows the wheels, as on a real vehicle, and not the body. The tires then pass the drive less
  // that resistance, and a wheel that rolls free already slips a little. The estimator takes the force of the tires from
  // the IMU, and the rest of a measured drive is the resistance. The default is for a simulated plant whose rolling
  // resistance acts on the body.
  bool rolling_resistance_in_wheels{ false };
  // [1/m] The deceleration from the drag of the air is this times the speed squared. The tires pass it, but the IMU does
  // not feel it as their force. Only rolling_resistance_in_wheels uses it.
  double air_drag{ 0.0 };
  // Tolerance of the slip ratio that comes from the tire rolling radius. The speed tolerance is separate. The scale
  // error that the wheel speed states adds speed_noise_deviations times its deviation (see Reading::scale_deviation).
  double slip_ratio_tolerance{ 0.0 };
  // [m/s] Tolerance of each of the measured ground speed and wheel speed that does not average out. At low speed it
  // hides more of the slip. The noise that the speed readings state adds to it (see TireSlip::ratio_deviation).
  double speed_sensing_tolerance{ 0.0 };
  // A difference of the wheel speed and the ground speed within this many standard deviations of the noise that their
  // readings state does not count as a wheel slip (see wheel_slip_threshold). The grip estimator filters the slip
  // ratio for its reading (see GripEstimatorParams::slip_change_deviation).
  double speed_noise_deviations{ 3.0 };
  // [m/s²] The least standard deviation of the IMU's longitudinal and lateral acceleration. An IMU reading that states
  // a larger one uses that.
  double acceleration_tolerance{ 0.05 };
  // The least standard deviation of the grade along the heading (rise over run). Gravity comes out of the acceleration
  // readings by the grade, so it adds g times this to their tolerance. An estimate that states a larger one uses that.
  double grade_tolerance{ 0.01 };
  // [m/s²] Standard deviation of the road load that the prediction model gives: mass, drive efficiency, tire drag.
  double resistance_model_tolerance{ 0.05 };
  // [m/s] The least speed that the slip ratio uses: (wheel speed − ground speed) / the faster of the two and this value.
  // It matches the tire model of the plant: a wheel slips against at least 1 m/s, and a side slips as a fraction of
  // its own speed (0).
  double slip_reference_floor{ 1.0 };
  // [m/s] The estimator reads the slip for grip only while the faster of the ground speed and the wheel speed is at
  // least this value. A side at rest grips with no slip until it slides, so its slip shows nothing of its grip. Below
  // this speed the forces also show nothing of the grip: static friction holds the sides whatever force they apply
  // below it.
  double slip_min_speed{ 0.0 };
  // [rad/s] The estimator reads the slip for grip only while the gyro yaw rate is at most this value. A skid-steer
  // turns with opposite forces on its sides, and the mean slip of its sides does not show its net drive.
  double slip_max_yaw_rate{ std::numeric_limits<double>::infinity() };
  // The fraction by which the kinematic yaw rate of the steering can be more than the true yaw rate (wheelbase, tire
  // stiffness). A larger shortfall counts toward a slide.
  double steering_model_tolerance{ 0.25 };
  // A wheel slips when the wheel speed and ground speed differ by more than this value plus the slip ratio below times
  // the speed. The margin allows for tire creep under drive and for noise in both speeds.
  double wheel_slip_threshold{ 0.2 };// [m/s]
  double wheel_slip_ratio_threshold{ 0.05 };
  // A tire is at its peak when it slips three times as much as a linear tire of the same force (see
  // GripEstimatorParams::tire_stiffness). The wheels also slip when their slip ratio is more than this margin times that
  // slip, past the errors of the two speeds: speed_noise_deviations times their stated deviations, and at least
  // peak_slip_least_margin. On ice the peak of the F-150 is at a slip ratio of 0.015, far below the threshold above.
  // Zero disables it. At a crawl, a small error of the state estimate is a large slip ratio, so the faster of the two
  // speeds must be at least peak_slip_min_speed.
  double peak_slip_margin{ 0.0 };
  double peak_slip_least_margin{ 0.02 };
  double peak_slip_min_speed{ 1.0 };// [m/s]
  // The estimator compares the gyro with the steering (within steering_model_tolerance and grip.noise_deviations
  // standard deviations of the steering reading and the gyro) to find understeer. It does this only when the speed and
  // the commanded yaw rate are at least these values.
  double understeer_min_speed{ 0.5 };// [m/s]
  double understeer_min_yaw_rate{ 0.05 };// [rad/s]
  // The slip angles of tires that grip make a vehicle with axles turn less than its steering asks, and hold back its
  // lateral acceleration at the start of a corner. A difference counts toward a slide only beyond these allowances. They
  // need axle_grip.
  SlipAngleParams slip_angle{};
};

// Learns the grip, the road load and the turn response of the ground from the local sensors. It predicts with the same
// kind of model as the controller, on the local ground.
template<MotionModel Model> class GroundEstimator
{
public:
  GroundEstimator(Model model, GroundEstimatorConfig config);

  // `previous_command` is the command that the drive applied since the last cycle.
  void update(const ControlCycleInput& input, const ControlInput& previous_command);
  // How much the vehicle needs its brakes, from now on (see GripEstimator::set_braking_need).
  void set_braking_need(BrakingNeed need) { grip_.set_braking_need(need); }
  void reset();
  // Call it when cycles are left out. The next update then compares nothing with the cycle before the gap: a speed that
  // changed in the gap is no load. What the vehicle learned stays.
  void forget_last_cycle();
  // `config` is that of the vehicle in its base_link, in both directions of travel. An estimate starts again only when
  // its own settings change.
  void set_config(const GroundEstimatorConfig& config);
  void set_model(const Model& model) { model_ = model; }
  // The direction in which the vehicle travels from now on. The inputs and the commands are in its travel frame (see
  // travel_frame.hpp). At a change of the direction:
  // - the learned grip and the learned turn response stay: they are of the ground,
  // - the learned road load starts again: a part of it, as an error of the grade, has the other sign on the way back.
  void set_travel_direction(TravelDirection direction);

  [[nodiscard]] auto estimate() const -> GroundEstimate;
  // In the travel frame.
  [[nodiscard]] auto config() const -> const GroundEstimatorConfig& { return config_; }
  [[nodiscard]] auto model() const -> const Model& { return model_; }

private:
  void align_wheel_speed(const ControlCycleInput& input);
  void observe_slip_angles(const VehicleState& measured, const ControlCycleInput& input);
  void observe_grip(const VehicleState& measured, const ControlCycleInput& input, const ControlInput& command);
  void observe_turn(const VehicleState& measured, const ControlCycleInput& input);
  void observe_load(const VehicleState& measured, const ControlCycleInput& input, const ControlInput& command);
  // The road load beyond the model, with its standard deviation. Empty until the estimate has settled: while the
  // vehicle moves, for three time constants of the estimator without a slide.
  [[nodiscard]] auto resistance_reading() const -> std::optional<ResistanceReading>;
  [[nodiscard]] auto grip_forces(const VehicleState& measured,
    const ImuReading& imu,
    const std::optional<SideDrives>& side_drives,
    const PlanarAcceleration& demanded,
    double demanded_yaw_rate,
    const PlanarAcceleration& delivered) const -> std::pair<PlanarAcceleration, PlanarAcceleration>;
  [[nodiscard]] auto stands(const VehicleState& measured) const -> bool;
  [[nodiscard]] auto at_rest(const VehicleState& measured) const -> bool;
  [[nodiscard]] auto slip_reading(const VehicleState& measured, const ImuReading& imu, double drive) const
    -> std::optional<double>;
  [[nodiscard]] auto steered_axle_corners_harder(const ImuReading& imu, double drive) const -> bool;
  [[nodiscard]] auto slip_reference_speed(double ground_speed, double wheel_speed) const -> double;
  [[nodiscard]] auto wheels_slipping(const VehicleState& measured) const -> bool;
  [[nodiscard]] auto tires_past_peak(const VehicleState& measured, const ImuReading& imu, double drive) const -> bool;
  [[nodiscard]] auto speed_difference_deviation() const -> double;
  [[nodiscard]] auto wheel_scale_bound() const -> double;
  [[nodiscard]] auto demanded_yaw_rate(const VehicleState& measured, const ControlCycleInput& input) const -> double;
  [[nodiscard]] auto surely_steered_yaw_rate(const VehicleState& measured, const ControlCycleInput& input) const
    -> double;
  [[nodiscard]] auto understeering(const VehicleState& measured, const ControlCycleInput& input) const -> bool;

  Model model_;
  GroundEstimatorConfig config_;// in the travel frame
  TravelDirection direction_{ TravelDirection::forward };
  LongitudinalDisturbanceEstimator disturbance_;
  GripEstimator grip_;
  TurnResponseEstimator turn_response_;
  SlipAngleAllowance slip_angles_;
  double speed_deviation_{};// [m/s] the standard deviation of the speed of the latest estimate
  double grade_deviation_{};// of the grade along the heading: that of the latest estimate, at least grade_tolerance
  double disturbance_settled_{};// [s] that the disturbance estimator has learned while moving, without a slide
  double last_elapsed_{};// [s] of the last control interval
  std::optional<VehicleState> last_measured_;
  ReadingHistory wheel_speed_history_{ 1.0 };// [s] of wheel speed, longer than the age of an estimate
  std::optional<Reading> wheel_speed_;// at the time of the latest estimate
  std::optional<WheelScale> wheel_scale_;// the learned scale error of the wheel speed
  bool wheels_aid_{ false };// the estimate has its speed from the wheels
  std::optional<double> last_slip_valid_at_;// [s] the time of the estimate of the last grip reading
};

extern template class GroundEstimator<AckermannModel>;
extern template class GroundEstimator<SkidSteerModel>;
extern template class GroundEstimator<TerrainAwareModel<AckermannModel>>;
extern template class GroundEstimator<TerrainAwareModel<SkidSteerModel>>;

static_assert(LearnsGround<GroundEstimator<AckermannModel>>);
static_assert(LearnsGround<GroundEstimator<SkidSteerModel>>);

}// namespace control
