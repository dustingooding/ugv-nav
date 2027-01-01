#pragma once

#include <utility>
#include <vector>

#include "control/ackermann_model.hpp"
#include "control/drive_command.hpp"
#include "control/motion_model.hpp"
#include "control/mpc_config.hpp"
#include "control/mpc_qp.hpp"
#include "control/qp_check.hpp"
#include "control/qp_solver.hpp"
#include "control/skid_steer_model.hpp"
#include "control/terrain_aware_model.hpp"
#include "control/tracking_controller.hpp"
#include "control/turn_response.hpp"

namespace control {

// Linear time-varying MPC for any MotionModel. Each solve linearizes the dynamics along a nominal trajectory: the
// previous solution, shifted by one step and simulated from the measured state. Each SQP iteration solves one condensed
// QP: its variables are the inputs u[0..N-1] and the slacks of the soft limits (see MpcQp).
template<MotionModel Model> class MpcController
{
public:
  static constexpr TurnInput turn_input{ Model::turn_input };

  MpcController(Model model, MpcConfig config);

  auto compute(const ControlRequest& request) -> ControllerOutput;
  void reset();
  // `config` is that of the vehicle in its base_link, in both directions of travel.
  void set_config(const MpcConfig& config);
  void set_model(const Model& model) { model_ = model; }
  // The direction in which the vehicle travels from now on. The requests and the commands are in its travel frame (see
  // travel_frame.hpp). A change of the direction starts the plan again.
  void set_travel_direction(TravelDirection direction);

  // In the travel frame.
  [[nodiscard]] auto config() const -> const MpcConfig& { return config_; }
  [[nodiscard]] auto model() const -> const Model& { return model_; }
  [[nodiscard]] auto horizon_steps() const -> int { return config_.horizon_steps; }
  [[nodiscard]] auto step_dt() const -> double { return config_.step_dt; }
  // The QP of the last solve, and the solver with its answer. They stay until the next solve. A hold solves no QP.
  [[nodiscard]] auto qp() const -> const CondensedQp& { return qp_.last(); }
  [[nodiscard]] auto qp_solver() const -> const QpSolver& { return qp_solver_; }
  // What the check found in all solves of this controller, also before a reset.
  [[nodiscard]] auto qp_check_tally() const -> const QpCheckTally& { return qp_check_tally_; }

private:
  [[nodiscard]] auto initial_nominal_inputs(const ControlRequest& request,
    const std::vector<ReferencePoint>& reference) const -> std::vector<ControlInput>;
  [[nodiscard]] auto clamp_to_limits(ControlInput input) const -> ControlInput;
  [[nodiscard]] auto hold(const VehicleState& measured, const ControlRequest& request, double compute_start_ms)
    -> ControllerOutput;
  [[nodiscard]] auto friction_limit(double grip) const -> double;
  void check_solution(const CondensedQp& problem, SolverDiagnostics& diagnostics);
  void forget_plan();

  Model model_;
  MpcConfig config_;// in the travel frame
  TravelDirection direction_{ TravelDirection::forward };
  std::vector<ControlInput> previous_inputs_;
  std::vector<HorizonStep> steps_;
  MpcQp qp_;
  QpSolver qp_solver_;
  QpChecker qp_checker_;
  QpCheckTally qp_check_tally_;
};

extern template class MpcController<AckermannModel>;
extern template class MpcController<SkidSteerModel>;
extern template class MpcController<TerrainAwareModel<AckermannModel>>;
extern template class MpcController<TerrainAwareModel<SkidSteerModel>>;

static_assert(TrackingController<MpcController<AckermannModel>>);
static_assert(TrackingController<MpcController<SkidSteerModel>>);

}// namespace control
