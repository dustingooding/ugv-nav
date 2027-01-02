#pragma once

#include <concepts>
#include <optional>
#include <vector>

#include <merit/merit.hpp>

#include "control/ground_estimate.hpp"
#include "control/qp_solver.hpp"
#include "control/reference.hpp"
#include "control/state_estimate.hpp"
#include "control/vehicle_state.hpp"

namespace control {

struct ControlRequest
{
  // The state of the vehicle and how well it is known. Its valid_at can be earlier than `time` by the sensing delay.
  StateEstimate estimate;
  ReferenceTrajectory reference;
  ControlInput previous_command;
  double elapsed{};// [s] time since the controller issued previous_command
  double time{};// [s] time of this control cycle
  std::optional<ImuReading> imu{};// inertial measurement, when the vehicle has one
  GroundEstimate ground{};// what the vehicle learned of the ground, with the readings of this cycle
};

struct SolverDiagnostics
{
  QpStatus status{ QpStatus::solved };
  int iterations{};
  // Times are thread CPU time (without preemption).
  double assembly_time_ms{};// controller code: linearize, condense, cost, constraints
  double solve_time_ms{};// the whole QP solve: factorization, transformation of the rows, active-set iterations
  double objective{};
  std::optional<merit::Result> check{};// of the last solution of this cycle, when the check is on (see QpCheckSettings)
  double check_time_ms{};

  // Total controller compute in this cycle. The real-time budget applies to this quantity.
  [[nodiscard]] auto compute_time_ms() const -> double { return assembly_time_ms + solve_time_ms + check_time_ms; }
};

// Whether the solver gave a solution in its last solve of this cycle, and the check did not reject it. All that count or
// report solver failures ask this. `status` and `check` give the reason.
[[nodiscard]] inline auto is_usable(const SolverDiagnostics& diagnostics) -> bool
{
  const bool rejected = diagnostics.check and not diagnostics.check->accepted();
  return is_usable(diagnostics.status) and not rejected;
}

struct ControllerOutput
{
  ControlInput command;
  std::vector<VehicleState> predicted_states;
  std::vector<ControlInput> predicted_inputs;
  SolverDiagnostics diagnostics;
};

// Anything that turns a reference trajectory into an actuator command over a prediction horizon.
template<typename T>
concept TrackingController = requires(T controller, const T& const_controller, const ControlRequest& request) {
  { controller.compute(request) } -> std::same_as<ControllerOutput>;
  controller.reset();
  { T::turn_input } -> std::convertible_to<TurnInput>;// what the turn of its command is
  { const_controller.horizon_steps() } -> std::convertible_to<int>;
  { const_controller.step_dt() } -> std::convertible_to<double>;
};

}// namespace control
