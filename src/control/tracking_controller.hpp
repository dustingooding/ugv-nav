#pragma once

#include <concepts>
#include <optional>
#include <vector>

#include "control/qp_solver.hpp"
#include "control/reference.hpp"
#include "control/vehicle_state.hpp"

namespace control {

// Drive [m/s²] the driven wheels or tracks apply, as force per unit vehicle mass (positive forward), and how far off it
// may be. The vehicle's interface reports its best source: a torque sensor or motor current, or the engine's own
// torque estimate on CAN, each with its own tolerance.
struct DriveMeasurement
{
  double value{};
  double tolerance{};
};

struct ControlRequest
{
  VehicleState state;
  ReferenceTrajectory reference;
  ControlInput previous_command;
  double elapsed{};// seconds since previous_command was issued
  std::optional<ImuReading> imu{};// inertial measurement, when the vehicle has one
  // Measured position of the turn actuator (steering angle, or the tracks' differential yaw rate), when sensed.
  std::optional<double> measured_turn{};
  // Surface speed of the driven wheels or tracks [m/s], from their speed sensors, when sensed.
  std::optional<double> wheel_speed{};
  // Drive the wheels or tracks apply, when sensed.
  std::optional<DriveMeasurement> drive{};
};

struct SolverDiagnostics
{
  QpStatus status{ QpStatus::solved };
  int iterations{};
  // Times are thread CPU time (preemption-excluded), except setup_time_ms which is OSQP's own wall-clock breakdown.
  double assembly_time_ms{};// our code: linearize, cost, constraints, sparse build
  double solve_time_ms{};// the whole QP solve: KKT factorization + ADMM iterations
  double setup_time_ms{};// OSQP-reported factorization time (a component of solve_time_ms), for the breakdown
  double objective{};

  // End-to-end controller compute this cycle; the quantity the algorithmic real-time budget applies to.
  [[nodiscard]] auto compute_time_ms() const -> double { return assembly_time_ms + solve_time_ms; }
};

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
  { const_controller.horizon_steps() } -> std::convertible_to<int>;
  { const_controller.step_dt() } -> std::convertible_to<double>;
};

}// namespace control
