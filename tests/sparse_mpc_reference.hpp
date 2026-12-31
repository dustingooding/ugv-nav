#pragma once

#include <vector>

#include "control/ackermann_model.hpp"
#include "control/motion_model.hpp"
#include "control/mpc_config.hpp"
#include "control/skid_steer_model.hpp"
#include "control/tracking_controller.hpp"
#include "osqp_reference.hpp"

// The reference of the QP that the MPC solves: the same problem with the states as variables and the dynamics as
// constraints, solved by OSQP with a tight tolerance.
namespace reference {

struct SparsePlan
{
  bool solved{};
  std::vector<control::ControlInput> inputs;
  double largest_slack{};// above zero, the plan breaks a soft limit
};

// The plan for one request with one SQP iteration. `previous_plan` holds the inputs of the cycle before it, and is empty
// for the first cycle.
template<control::MotionModel Model>
auto sparse_plan(const Model& model,
  const control::MpcConfig& config,
  const control::ControlRequest& request,
  const std::vector<control::ControlInput>& previous_plan) -> SparsePlan;

}// namespace reference
