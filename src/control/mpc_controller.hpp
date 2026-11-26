#pragma once

#include <optional>
#include <vector>

#include "control/ackermann_model.hpp"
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

private:
  [[nodiscard]] auto initial_nominal_inputs(const ControlRequest& request,
    const std::vector<ReferencePoint>& reference) const -> std::vector<ControlInput>;
  [[nodiscard]] auto rollout(const VehicleState& start, const std::vector<ControlInput>& inputs) const
    -> std::vector<VehicleState>;
  [[nodiscard]] auto clamp_to_limits(ControlInput input) const -> ControlInput;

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
