#pragma once

#include <limits>
#include <optional>
#include <utility>
#include <vector>

#include "control/ackermann_model.hpp"
#include "control/axle_grip.hpp"
#include "control/side_grip.hpp"
#include "control/turn_response.hpp"
#include "control/disturbance_estimator.hpp"
#include "control/grip_estimator.hpp"
#include "control/motion_model.hpp"
#include "control/qp_solver.hpp"
#include "control/reading_history.hpp"
#include "control/skid_steer_model.hpp"
#include "control/terrain_aware_model.hpp"
#include "control/tracking_controller.hpp"

namespace control {

// Quadratic cost weights. Rate weights apply to (change per second)², so they do not depend on step_dt. Turn weights
// use the turn unit of the model: steering angle for Ackermann, yaw rate for skid-steer.
struct MpcWeights
{
  double lateral{ 4.0 };
  double longitudinal{ 0.5 };
  double heading{ 8.0 };
  double speed{ 4.0 };
  double acceleration{ 0.1 };
  double turn{ 2.0 };// penalizes the difference from the curvature feedforward
  double acceleration_rate{ 0.5 };
  double turn_rate{ 4.0 };
  double terminal_factor{ 4.0 };
  double constraint_violation{ 1000.0 };// for soft limits: speed range, coupled limits (skid-steer side speeds)
};

struct MpcConfig
{
  int horizon_steps{ 30 };
  double step_dt{ 0.1 };
  int sqp_iterations{ 1 };
  MpcWeights weights{};
  LongitudinalLimits longitudinal{};
  QpSettings solver{};
  double real_time_budget_ms{ 1.0 };// compute-time deadline. A longer solve counts as a deadline miss in the report.
  // Low-pass time constant of the unmodeled-load estimate (offset-free speed tracking). A value <= 0 disables it.
  double disturbance_time_constant{ 0.5 };
  // Grip that the controller learns from the accelerometer. Drive and cornering stay within grip_margin of it. The
  // default nominal grip is infinite, which disables the friction circle.
  GripEstimatorParams grip{};
  double grip_margin{ 0.9 };
  // The controller's own copy of the axle layout. With it, the tire force of each axle stays within grip_margin of its
  // share of the grip (see axle_shares): a quick steering change thus uses the grip of the front axle. Without it, one
  // friction circle holds the tire force of the whole vehicle.
  std::optional<AxleGripLayout> axle_grip;
  // The controller's own copy of the side layout. With it, the grip reading takes the force of the side that works
  // hardest (see hardest_side_force): in a turn the outer side also works against the scrub of the inner side, so
  // it reaches its grip first. The prediction keeps one friction circle for the whole vehicle.
  std::optional<SideGripLayout> side_grip;
  // The drive holds a wheel or side speed, not a torque. Then the ground force can be more than the commanded drive
  // while the sides catch up to their speed, so the grip reading takes the drive from the IMU alone.
  bool speed_driven{ false };
  // Learns the fraction of the commanded yaw rate that the body turns, and predicts with it (see
  // TurnResponseEstimator). Sides that slip turn less than the difference of their speeds. The default disables it.
  TurnResponseParams turn_response{};
  // [m/s²] Tolerance of the inferred drive (IMU acceleration minus the modeled and learned road load). The controller
  // uses it when no drive sensor is available. The default is infinite, so the slip is read only against a measured
  // drive. Reasons: an unmodeled load (mud) can put the inferred drive off by more than the drive until the load is
  // learned, and the learned load also includes actuator lag.
  double inferred_drive_tolerance{ std::numeric_limits<double>::infinity() };
  // Tolerance of the slip ratio that comes from the tire rolling radius. The speed tolerance is separate.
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
  // Standard deviation of the grade and the cross slope (rise over run) that the attitude shows. Gravity comes out of
  // the acceleration readings by the attitude, so it adds g times this to their tolerance.
  double grade_tolerance{ 0.01 };
  // [m/s²] Standard deviation of the road load that the prediction model gives: mass, drive efficiency, tire drag.
  double resistance_model_tolerance{ 0.05 };
  // [m/s] The least speed that the slip ratio uses: (wheel speed − ground speed) / the faster of the two and this value.
  // It matches the tire model of the plant: a wheel slips against at least 1 m/s, and a side slips as a fraction of
  // its own speed (0).
  double slip_reference_floor{ 1.0 };
  // [m/s] The controller reads the slip for grip only while the faster of the ground speed and the wheel speed is at
  // least this value. A side at rest grips with no slip until it slides, so its slip shows nothing of its grip. Below
  // this speed the forces also show nothing of the grip: static friction holds the sides whatever force they apply
  // below it.
  double slip_min_speed{ 0.0 };
  // [rad/s] The controller reads the slip for grip only while the gyro yaw rate is at most this value. A skid-steer
  // turns with opposite forces on its sides, and the mean slip of its sides does not show its net drive.
  double slip_max_yaw_rate{ std::numeric_limits<double>::infinity() };
  // The fraction by which the kinematic yaw rate of the steering can be more than the true yaw rate (wheelbase, tire
  // stiffness). A larger shortfall counts toward a slide.
  double steering_model_tolerance{ 0.25 };
  // A wheel slips when the wheel speed and ground speed differ by more than this value plus the slip ratio below times
  // the speed. The margin allows for tire creep under drive and for noise in both speeds.
  double wheel_slip_threshold{ 0.2 };// [m/s]
  double wheel_slip_ratio_threshold{ 0.05 };
  // The controller compares the gyro with the steering (within steering_model_tolerance and grip.noise_deviations
  // standard deviations of the steering reading and the gyro) to find understeer. It does this only when the speed and
  // the commanded yaw rate are at least these values.
  double understeer_min_speed{ 0.5 };// [m/s]
  double understeer_min_yaw_rate{ 0.05 };// [rad/s]
};

// Linear time-varying MPC for any MotionModel. Each solve linearizes the dynamics along a nominal trajectory: the
// previous solution, shifted by one step and simulated from the measured state. Each SQP iteration solves one sparse
// QP. The QP variables are the states z[0..N], the inputs u[0..N-1] and, for a model with coupled limits, the slacks
// s[0..N-1].
template<MotionModel Model> class MpcController
{
public:
  MpcController(Model model, MpcConfig config);

  auto compute(const ControlRequest& request) -> ControllerOutput;
  void reset();
  void set_config(const MpcConfig& config);
  void set_model(const Model& model) { model_ = model; }

  [[nodiscard]] auto config() const -> const MpcConfig& { return config_; }
  [[nodiscard]] auto model() const -> const Model& { return model_; }
  [[nodiscard]] auto horizon_steps() const -> int { return config_.horizon_steps; }
  [[nodiscard]] auto step_dt() const -> double { return config_.step_dt; }
  // [m/s²] The estimated unmodeled longitudinal deceleration that the controller plans with.
  [[nodiscard]] auto disturbance() const -> double { return disturbance_.estimate(); }
  // [m/s²] The estimated grip: the radius of the friction circle of the ground below the vehicle.
  [[nodiscard]] auto grip() const -> double { return grip_.estimate(); }
  // The fraction of the commanded yaw rate that the controller predicts the body turns.
  [[nodiscard]] auto turn_response() const -> double { return turn_response_.estimate(); }
  // What the last cycle measured of the grip of the ground (see GripEstimator::reading).
  [[nodiscard]] auto grip_reading() const -> const std::optional<GripReading>& { return grip_.reading(); }
  // The road load beyond the model that the controller learned, with its standard deviation. Empty until the estimate
  // has settled: while the vehicle moves, for three time constants of the estimator without a slide.
  [[nodiscard]] auto resistance_reading() const -> std::optional<ResistanceReading>;

private:
  [[nodiscard]] auto initial_nominal_inputs(const ControlRequest& request,
    const std::vector<ReferencePoint>& reference) const -> std::vector<ControlInput>;
  [[nodiscard]] auto clamp_to_limits(ControlInput input) const -> ControlInput;
  void observe(const VehicleState& measured, const ControlRequest& request);
  void observe_grip(const VehicleState& measured, const ControlRequest& request);
  void observe_turn(const VehicleState& measured, const ControlRequest& request);
  [[nodiscard]] auto demanded_yaw_rate(const VehicleState& measured, const ControlRequest& request) const -> double;
  void align_wheel_speed(const ControlRequest& request);
  [[nodiscard]] auto wheels_slipping(const VehicleState& measured) const -> bool;
  [[nodiscard]] auto speed_difference_deviation() const -> double;
  [[nodiscard]] auto at_rest(const VehicleState& measured) const -> bool;
  [[nodiscard]] auto hold(const VehicleState& measured, const ControlRequest& request, double compute_start_ms)
    -> ControllerOutput;
  [[nodiscard]] auto slip_reading(const VehicleState& measured,
    const ImuReading& imu,
    double drive) const -> std::optional<double>;
  [[nodiscard]] auto steered_axle_corners_harder(const ImuReading& imu, double drive) const -> bool;
  [[nodiscard]] auto slip_reference_speed(double ground_speed, double wheel_speed) const -> double;
  [[nodiscard]] auto grip_forces(const VehicleState& measured,
    const ImuReading& imu,
    const std::optional<SideDrives>& side_drives,
    const PlanarAcceleration& demanded,
    double demanded_yaw_rate,
    const PlanarAcceleration& delivered) const -> std::pair<PlanarAcceleration, PlanarAcceleration>;
  [[nodiscard]] auto understeering(const VehicleState& measured, const ControlRequest& request) const -> bool;
  [[nodiscard]] auto surely_steered_yaw_rate(const VehicleState& measured, const ControlRequest& request) const
    -> double;
  [[nodiscard]] auto friction_limit() const -> double;
  void forget_plan();

  Model model_;
  MpcConfig config_;
  std::vector<ControlInput> previous_inputs_;
  std::optional<Eigen::VectorXd> previous_solution_;
  QpSolver qp_solver_;
  LongitudinalDisturbanceEstimator disturbance_;
  GripEstimator grip_;
  TurnResponseEstimator turn_response_;
  double lateral_gravity_{};// cross-slope pull that the tires also hold, from the latest IMU attitude
  double speed_deviation_{};// [m/s] the standard deviation of the speed of the latest estimate
  double disturbance_settled_{};// [s] that the disturbance estimator has learned while moving, without a slide
  double last_elapsed_{};// [s] of the last control interval
  std::optional<VehicleState> last_measured_;
  ReadingHistory wheel_speed_history_{ 1.0 };// [s] of wheel speed, longer than the age of an estimate
  std::optional<Reading> wheel_speed_;// at the time of the latest estimate
  std::optional<double> last_slip_valid_at_;// [s] the time of the estimate of the last grip reading
};

extern template class MpcController<AckermannModel>;
extern template class MpcController<SkidSteerModel>;
extern template class MpcController<TerrainAwareModel<AckermannModel>>;
extern template class MpcController<TerrainAwareModel<SkidSteerModel>>;

static_assert(TrackingController<MpcController<AckermannModel>>);
static_assert(TrackingController<MpcController<SkidSteerModel>>);

}// namespace control
