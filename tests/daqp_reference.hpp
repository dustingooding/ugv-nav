#pragma once

#include <memory>

#include <Eigen/Dense>

#include "control/condensed_qp.hpp"
#include "control/qp_solver.hpp"

namespace reference {

// Solves a CondensedQp with DAQP, a dual active-set method. It is the reference of control::QpSolver and has its interface.
// - Each solve starts from the working set of the last one: the constraints that were active. The first solve, and each
//   solve after reset(), after a failure or after a change of a size of the problem, starts with all slacks at zero.
// - It allocates memory only when a size of the problem changes.
// - One instance serves one control loop. It is not thread-safe.
class DaqpSolver
{
public:
  DaqpSolver();
  ~DaqpSolver();
  DaqpSolver(DaqpSolver&&) noexcept;
  auto operator=(DaqpSolver&&) noexcept -> DaqpSolver&;
  DaqpSolver(const DaqpSolver&) = delete;
  auto operator=(const DaqpSolver&) -> DaqpSolver& = delete;

  // The status is `failed` for a problem with a value that is not a number, for a Hessian that is not positive definite,
  // and when DAQP gives up.
  auto solve(const control::CondensedQp& problem, const control::QpSettings& settings) -> control::QpResult;
  // Forgets the working set, so the next solve starts cold.
  void reset();

  // The solution of the last solve. It is finite when the status is usable.
  [[nodiscard]] auto inputs() const -> const Eigen::VectorXd&;
  [[nodiscard]] auto slacks() const -> const Eigen::VectorXd&;
  // The multipliers of the last solve: of the inputs, then of the slacks, then of the rows. A multiplier is positive at an
  // upper bound, negative at a lower bound, and zero for a constraint that is not active.
  [[nodiscard]] auto multipliers() const -> const Eigen::VectorXd&;

private:
  struct Workspace;
  std::unique_ptr<Workspace> workspace_;
};

}// namespace reference
