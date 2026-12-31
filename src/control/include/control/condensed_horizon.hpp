#pragma once

#include <Eigen/Dense>

#include "control/motion_model.hpp"
#include "control/vehicle_state.hpp"

namespace control {

// A value at step k of the horizon that is linear in its state and its input: state · z_k + input · u_k + constant.
struct StepForm
{
  StateVector state{ StateVector::Zero() };
  InputVector input{ InputVector::Zero() };
  double constant{};
};

// The same value as a function of all inputs u of the horizon: gradient · u + constant.
struct HorizonForm
{
  Eigen::VectorXd gradient;
  double constant{};
};

// The prediction of the states with the dynamics z_{k+1} = A_k z_k + B_k u_k + c_k put into it: z_k = T_k u + t_k. A QP
// on it has only the inputs u = [u_0..u_{N-1}] as variables.
// - T_k has zeros past the inputs before step k, and the functions use only the part before that.
// - Only resize() allocates memory.
class CondensedHorizon
{
public:
  void resize(int steps);

  [[nodiscard]] auto steps() const -> int { return static_cast<int>(states_.cols()) - 1; }

  // The prediction starts at `start`. Then each call of append() adds the next step.
  void start(const StateVector& start);
  void append(int step, const LinearizedDynamics& dynamics);

  // `form` must have a gradient of the size of u.
  void express(int step, const StepForm& value, HorizonForm& form) const;

  // Adds the cost 1/2 (z_k - target)' weight (z_k - target) of the states z_1..z_N to the lower triangle of `hessian`
  // and to `gradient`. `weight(k)` and `target(k)` give the values of step k, and `dynamics(k)` those that append() got.
  template<typename Weight, typename Target, typename Dynamics>
  void add_state_cost(const Weight& weight,
    const Target& target,
    const Dynamics& dynamics,
    Eigen::MatrixXd& hessian,
    Eigen::VectorXd& gradient) const;

private:
  static constexpr auto column_of(int step) -> int { return state_size * step; }

  // The gradient of each state: rows are inputs, and the columns 4k..4k+3 hold the transpose of T_k.
  Eigen::MatrixXd gradients_;
  Eigen::Matrix<double, state_size, Eigen::Dynamic> states_;// t_k in column k
};

// A backward pass over the steps. The cost of step j+1 and of all later steps, as a function of z_{j+1}, has the Hessian
// `curvature` and, at u = 0, the gradient `slope`. Row block j of the Hessian is then B_j' curvature T_{j+1}.
template<typename Weight, typename Target, typename Dynamics>
void CondensedHorizon::add_state_cost(const Weight& weight,
  const Target& target,
  const Dynamics& dynamics,
  Eigen::MatrixXd& hessian,
  Eigen::VectorXd& gradient) const
{
  StateMatrix curvature = StateMatrix::Zero();
  StateVector slope = StateVector::Zero();
  for (int j = steps() - 1; j >= 0; --j) {
    if (j + 1 < steps()) {
      const StateMatrix& later = dynamics(j + 1).A;
      curvature = (later.transpose() * curvature * later).eval();
      slope = (later.transpose() * slope).eval();
    }
    const StateMatrix step_weight = weight(j + 1);
    curvature += step_weight;
    slope += step_weight * (states_.col(j + 1) - target(j + 1));

    const InputMatrix& input_effect = dynamics(j).B;
    const Eigen::Matrix<double, input_size, state_size> weighted = input_effect.transpose() * curvature;
    const int row = input_size * j;
    const int columns = row + input_size;
    hessian.block(row, 0, input_size, columns).noalias() +=
      weighted.lazyProduct(gradients_.block(0, column_of(j + 1), columns, state_size).transpose());
    gradient.segment<input_size>(row) += input_effect.transpose() * slope;
  }
}

}// namespace control
