#pragma once

#include <concepts>
#include <optional>
#include <vector>

#include "control/qp_solver.hpp"
#include "control/reference.hpp"
#include "control/track_drive_command.hpp"
#include "control/vehicle_state.hpp"

namespace control {

// [m/s²] Drive that the driven wheels or tracks apply, as force per unit vehicle mass (positive forward), and its
// tolerance. The vehicle interface gives its best source: a torque sensor, motor current, or the torque estimate of the
// engine on CAN. Each source has its own tolerance. A vehicle on tracks with a motor for each track also reads the
// drive of each track. Then `value` is their sum.
struct DriveMeasurement
{
  double value{};
  double tolerance{};
  std::optional<TrackDrives> tracks{};
};

struct ControlRequest
{
  VehicleState state;
  ReferenceTrajectory reference;
  ControlInput previous_command;
  double elapsed{};// [s] time since the controller issued previous_command
  double time{};// [s] time of this control cycle
  // [s] Time at which the sensors read the measurements in this request. It is earlier than `time` by the sensing
  // delay.
  double measured_at{};
  std::optional<ImuReading> imu{};// inertial measurement, when the vehicle has one
  // Measured position of the turn actuator (steering angle, or the yaw rate from the track speed difference), when
  // sensed.
  std::optional<double> measured_turn{};
  // [m/s] Surface speed of the driven wheels or tracks, from their speed sensors, when sensed.
  std::optional<double> wheel_speed{};
  // Drive that the wheels or tracks apply, when sensed.
  std::optional<DriveMeasurement> drive{};
};

struct SolverDiagnostics
{
  QpStatus status{ QpStatus::solved };
  int iterations{};
  // Times are thread CPU time (without preemption). setup_time_ms is the exception: it is the wall-clock breakdown that
  // OSQP reports.
  double assembly_time_ms{};// controller code: linearize, cost, constraints, sparse build
  double solve_time_ms{};// the whole QP solve: KKT factorization + ADMM iterations
  double setup_time_ms{};// factorization time that OSQP reports (part of solve_time_ms)
  double objective{};

  // Total controller compute in this cycle. The real-time budget applies to this quantity.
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
