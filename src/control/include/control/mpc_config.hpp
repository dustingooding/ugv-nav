#pragma once

#include <optional>

#include "control/axle_grip.hpp"
#include "control/qp_check.hpp"
#include "control/qp_solver.hpp"
#include "control/vehicle_state.hpp"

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
  QpCheckSettings qp_check{};
  double real_time_budget_ms{ 1.0 };// compute-time deadline. A longer solve counts as a deadline miss in the report.
  // Drive and cornering stay within this fraction of the grip of the ground estimate. Without a grip, there is no
  // friction circle.
  double grip_margin{ 0.9 };
  // The controller's own copy of the axle layout. With it, the tire force of each axle stays within grip_margin of its
  // share of the grip (see axle_shares): a quick steering change thus uses the grip of the front axle. Without it, one
  // friction circle holds the tire force of the whole vehicle.
  std::optional<AxleGripLayout> axle_grip;
};

}// namespace control
