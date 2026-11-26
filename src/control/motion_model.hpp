#pragma once

#include <concepts>
#include <vector>

#include "control/vehicle_state.hpp"

namespace control {

// Continuous-time Jacobians of the state derivative with respect to state and input.
struct ContinuousJacobians
{
  StateMatrix state;
  InputMatrix input;
};

// Discrete affine model: z[k+1] = A z[k] + B u[k] + c
struct LinearizedDynamics
{
  StateMatrix A;
  InputMatrix B;
  StateVector c;
};

// A kinematic vehicle model the MPC can predict with: dynamics, their Jacobians, and the turn input's limits.
template<typename Model>
concept MotionModel = requires(const Model& model, const VehicleState& state, const ControlInput& input, double value) {
  { model.derivative(state, input) } -> std::same_as<StateVector>;
  { model.jacobians(state, input) } -> std::same_as<ContinuousJacobians>;
  { model.turn_limits() } -> std::same_as<TurnLimits>;
  { model.coupled_limits() } -> std::same_as<std::vector<CoupledLimit>>;
  // Turn input that follows a path of the given curvature at the given speed.
  { model.feedforward_turn(value, value) } -> std::convertible_to<double>;
  // Acceleration input that yields `desired` net acceleration at a reference state (e.g. compensating a grade).
  { model.feedforward_acceleration(state, value) } -> std::convertible_to<double>;
  // Turn input to hold while braking when no optimal solution is available, given the previous one.
  { model.fallback_turn(value) } -> std::convertible_to<double>;
};

// Fourth-order Runge-Kutta step with inputs held constant over dt.
template<MotionModel Model>
auto step(const Model& model, const VehicleState& state, const ControlInput& input, double dt) -> VehicleState
{
  const StateVector z = to_vector(state);
  const StateVector k1 = model.derivative(state, input);
  const StateVector k2 = model.derivative(to_state(z + 0.5 * dt * k1), input);
  const StateVector k3 = model.derivative(to_state(z + 0.5 * dt * k2), input);
  const StateVector k4 = model.derivative(to_state(z + dt * k3), input);
  return to_state(z + dt / 6.0 * (k1 + 2.0 * k2 + 2.0 * k3 + k4));
}

// First-order discretization of the Jacobians, with the affine term chosen so that the linear model
// reproduces step() exactly at the linearization point.
template<MotionModel Model>
auto linearize(const Model& model, const VehicleState& state, const ControlInput& input, double dt)
  -> LinearizedDynamics
{
  const auto jacobians = model.jacobians(state, input);
  LinearizedDynamics linear;
  linear.A = StateMatrix::Identity() + dt * jacobians.state;
  linear.B = dt * jacobians.input;
  linear.c = to_vector(step(model, state, input, dt)) - linear.A * to_vector(state) - linear.B * to_vector(input);
  return linear;
}

}// namespace control
