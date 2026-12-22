#pragma once

#include <optional>
#include <utility>
#include <vector>

#include "control/ackermann_model.hpp"
#include "control/axle_grip.hpp"
#include "control/motion_model.hpp"
#include "control/qp_solver.hpp"
#include "control/skid_steer_model.hpp"
#include "control/terrain_aware_model.hpp"
#include "control/tracking_controller.hpp"
#include "control/turn_response.hpp"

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
  // Drive and cornering stay within this fraction of the grip of the ground estimate. Without a grip, there is no
  // friction circle.
  double grip_margin{ 0.9 };
  // The controller's own copy of the axle layout. With it, the tire force of each axle stays within grip_margin of its
  // share of the grip (see axle_shares): a quick steering change thus uses the grip of the front axle. Without it, one
  // friction circle holds the tire force of the whole vehicle.
  std::optional<AxleGripLayout> axle_grip;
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

private:
  [[nodiscard]] auto initial_nominal_inputs(const ControlRequest& request,
    const std::vector<ReferencePoint>& reference) const -> std::vector<ControlInput>;
  [[nodiscard]] auto clamp_to_limits(ControlInput input) const -> ControlInput;
  [[nodiscard]] auto hold(const VehicleState& measured, const ControlRequest& request, double compute_start_ms)
    -> ControllerOutput;
  [[nodiscard]] auto friction_limit(double grip) const -> double;
  void forget_plan();

  Model model_;
  MpcConfig config_;
  std::vector<ControlInput> previous_inputs_;
  std::optional<Eigen::VectorXd> previous_solution_;
  QpSolver qp_solver_;
};

extern template class MpcController<AckermannModel>;
extern template class MpcController<SkidSteerModel>;
extern template class MpcController<TerrainAwareModel<AckermannModel>>;
extern template class MpcController<TerrainAwareModel<SkidSteerModel>>;

static_assert(TrackingController<MpcController<AckermannModel>>);
static_assert(TrackingController<MpcController<SkidSteerModel>>);

}// namespace control
