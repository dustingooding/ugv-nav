#pragma once

#include <optional>
#include <vector>

#include "control/ackermann_model.hpp"
#include "control/disturbance_estimator.hpp"
#include "control/grip_estimator.hpp"
#include "control/motion_model.hpp"
#include "control/qp_solver.hpp"
#include "control/skid_steer_model.hpp"
#include "control/terrain_aware_model.hpp"
#include "control/tracking_controller.hpp"

namespace control {

// Quadratic cost weights. Rate weights apply to (change per second)^2 so they are independent of step_dt.
// Turn weights are in the model's turn units: steering angle for Ackermann, yaw rate for skid-steer.
struct MpcWeights
{
  double lateral{ 4.0 };
  double longitudinal{ 0.5 };
  double heading{ 8.0 };
  double speed{ 4.0 };
  double acceleration{ 0.1 };
  double turn{ 2.0 };// penalizes deviation from curvature feedforward
  double acceleration_rate{ 0.5 };
  double turn_rate{ 4.0 };
  double terminal_factor{ 4.0 };
  double constraint_violation{ 1000.0 };// soft limits: speed range, coupled limits (skid-steer track speeds)
};

struct MpcConfig
{
  int horizon_steps{ 30 };
  double step_dt{ 0.1 };
  int sqp_iterations{ 1 };
  MpcWeights weights{};
  LongitudinalLimits longitudinal{};
  QpSettings solver{};
  double real_time_budget_ms{ 1.0 };// compute-time deadline; exceeding it is a deadline miss (reporting only for now)
  // Low-pass time constant of the unmodelled-load estimate (offset-free speed tracking); <= 0 disables it.
  double disturbance_time_constant{ 0.5 };
  // Grip learned from accelerometer readings; the plan keeps drive and cornering within grip_margin of it.
  // The default nominal (infinite) leaves the friction circle out.
  GripEstimatorParams grip{};
  double grip_margin{ 0.9 };
};

// Linear time-varying MPC over any MotionModel. Each solve linearizes the dynamics along a nominal trajectory
// (the previous solution shifted in time, rolled out from the measured state) and solves one sparse QP per SQP
// iteration over states z[0..N], inputs u[0..N-1] and, when the model has coupled limits, slacks s[0..N-1].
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
  // Estimated unmodelled longitudinal deceleration [m/s²] the controller currently plans with.
  [[nodiscard]] auto disturbance() const -> double { return disturbance_.estimate(); }
  // Estimated grip [m/s²]: the radius of the friction circle the ground currently offers.
  [[nodiscard]] auto grip() const -> double { return grip_.estimate(); }

private:
  [[nodiscard]] auto initial_nominal_inputs(const ControlRequest& request,
    const std::vector<ReferencePoint>& reference) const -> std::vector<ControlInput>;
  [[nodiscard]] auto clamp_to_limits(ControlInput input) const -> ControlInput;
  void observe(const VehicleState& measured, const ControlRequest& request);
  void observe_grip(const VehicleState& measured, const ControlRequest& request);
  [[nodiscard]] auto friction_limit() const -> double;
  void forget_plan();

  Model model_;
  MpcConfig config_;
  std::vector<ControlInput> previous_inputs_;
  std::optional<Eigen::VectorXd> previous_solution_;
  QpSolver qp_solver_;
  LongitudinalDisturbanceEstimator disturbance_;
  GripEstimator grip_;
  double lateral_gravity_{};// cross-slope pull the tyres must also hold, from the latest IMU attitude
  std::optional<VehicleState> last_measured_;
};

extern template class MpcController<AckermannModel>;
extern template class MpcController<SkidSteerModel>;
extern template class MpcController<TerrainAwareModel<AckermannModel>>;
extern template class MpcController<TerrainAwareModel<SkidSteerModel>>;

static_assert(TrackingController<MpcController<AckermannModel>>);
static_assert(TrackingController<MpcController<SkidSteerModel>>);

}// namespace control
