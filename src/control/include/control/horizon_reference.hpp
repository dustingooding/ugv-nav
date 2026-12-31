#pragma once

#include <algorithm>
#include <cstddef>
#include <vector>

#include "control/angles.hpp"
#include "control/motion_model.hpp"
#include "control/mpc_config.hpp"
#include "control/reference.hpp"
#include "control/tracking_controller.hpp"
#include "control/vehicle_state.hpp"

namespace control {

// Reference states, with the yaw unwrapped to agree with the vehicle heading, and the feedforward inputs.
struct HorizonReference
{
  std::vector<StateVector> states;
  std::vector<InputVector> inputs;
  // The part of the feedforward that the environment sets (road load, path curvature), not the speed plan. The rate
  // cost does not penalize changes in this part.
  std::vector<InputVector> imposed_inputs;
  std::vector<ReferencePoint> points;
  TrackingMode tracking{ TrackingMode::heading_speed };
};

// A heading command asks for a speed, but it has no plan that the vehicle can reach it. The speed of the reference
// rises from the measured speed at most at the acceleration that the model can give along the commanded heading,
// after the grade and the road load at each point. On a grade that the vehicle cannot climb, the reference speed is
// zero. Thus the plan does not turn away from the commanded heading to gain speed.
template<MotionModel Model>
void limit_to_reachable_speed(std::vector<ReferencePoint>& points,
  const VehicleState& measured,
  const Model& model,
  double max_acceleration,
  double step_dt)
{
  double reachable = std::max(0.0, measured.speed);
  points.front().speed = std::min(points.front().speed, reachable);
  for (std::size_t k = 1; k < points.size(); ++k) {
    const auto& previous = points[k - 1];
    const double load =
      model.feedforward_acceleration({ .x = previous.x, .y = previous.y, .yaw = previous.yaw, .speed = previous.speed }, 0.0);
    reachable = std::max(0.0, reachable + (max_acceleration - load) * step_dt);
    points[k].speed = std::min(points[k].speed, reachable);
  }
}

template<MotionModel Model>
auto prepare_reference(const ControlRequest& request, const Model& model, const MpcConfig& config) -> HorizonReference
{
  const int steps = config.horizon_steps;
  const auto& longitudinal = config.longitudinal;
  const auto turn = model.turn_limits();
  std::vector<ReferencePoint> points = request.reference.points;
  const auto& here = request.estimate.state;
  if (points.empty()) { points.push_back({ .x = here.x, .y = here.y, .yaw = here.yaw }); }
  points.resize(static_cast<std::size_t>(steps + 1), points.back());

  HorizonReference reference{ .states = {},
    .inputs = {},
    .imposed_inputs = {},
    .points = points,
    .tracking = request.reference.tracking };
  if (request.reference.tracking == TrackingMode::heading_speed) {
    limit_to_reachable_speed(points, request.estimate.state, model, longitudinal.max_acceleration, config.step_dt);
  }

  double previous_yaw = request.estimate.state.yaw;
  for (const auto& point : points) {
    previous_yaw = unwrap_near(point.yaw, previous_yaw);
    reference.states.emplace_back(point.x, point.y, previous_yaw, point.speed);
  }
  for (int k = 0; k < steps; ++k) {
    const auto& point = points[static_cast<std::size_t>(k)];
    const double planned_acceleration =
      (points[static_cast<std::size_t>(k) + 1].speed - point.speed) / config.step_dt;
    const double acceleration = model.feedforward_acceleration(
      { .x = point.x, .y = point.y, .yaw = point.yaw, .speed = point.speed }, planned_acceleration);
    const double feedforward = model.feedforward_turn(point.curvature, point.speed);
    reference.inputs.emplace_back(
      std::clamp(acceleration, -longitudinal.max_deceleration, longitudinal.max_acceleration),
      std::clamp(feedforward, -turn.max_turn, turn.max_turn));
    reference.imposed_inputs.emplace_back(acceleration - planned_acceleration, feedforward);
  }
  return reference;
}

inline auto shift_inputs(const std::vector<ControlInput>& inputs, double shift_steps) -> std::vector<ControlInput>
{
  std::vector<ControlInput> shifted;
  const auto last = static_cast<double>(inputs.size() - 1);
  for (std::size_t k = 0; k < inputs.size(); ++k) {
    const double source = std::min(static_cast<double>(k) + shift_steps, last);
    const auto lower = static_cast<std::size_t>(source);
    const auto upper = std::min(lower + 1, inputs.size() - 1);
    const double t = source - static_cast<double>(lower);
    shifted.push_back({ .acceleration = (1 - t) * inputs[lower].acceleration + t * inputs[upper].acceleration,
      .turn = (1 - t) * inputs[lower].turn + t * inputs[upper].turn });
  }
  return shifted;
}

template<MotionModel Model>
auto rollout(const Model& model, const VehicleState& start, const std::vector<ControlInput>& inputs, double dt)
  -> std::vector<VehicleState>
{
  std::vector<VehicleState> states{ start };
  for (const auto& input : inputs) { states.push_back(step(model, states.back(), input, dt)); }
  return states;
}

}// namespace control
