#include "control/condensed_horizon.hpp"

namespace control {

void CondensedHorizon::resize(int steps)
{
  gradients_.setZero(input_size * steps, state_size * (steps + 1));
  states_.setZero(state_size, steps + 1);
}

void CondensedHorizon::start(const StateVector& start) { states_.col(0) = start; }

void CondensedHorizon::append(int step, const LinearizedDynamics& dynamics)
{
  const int earlier_inputs = input_size * step;
  gradients_.block(0, column_of(step + 1), earlier_inputs, state_size).noalias() =
    gradients_.block(0, column_of(step), earlier_inputs, state_size).lazyProduct(dynamics.A.transpose());
  gradients_.block<input_size, state_size>(earlier_inputs, column_of(step + 1)) = dynamics.B.transpose();
  states_.col(step + 1) = dynamics.A * states_.col(step) + dynamics.c;
}

void CondensedHorizon::express(int step, const StepForm& value, HorizonForm& form) const
{
  const int earlier_inputs = input_size * step;
  form.gradient.setZero();
  form.gradient.head(earlier_inputs).noalias() =
    gradients_.block(0, column_of(step), earlier_inputs, state_size).lazyProduct(value.state);
  if (step < steps()) { form.gradient.segment<input_size>(earlier_inputs) = value.input; }
  form.constant = value.state.dot(states_.col(step)) + value.constant;
}

}// namespace control
