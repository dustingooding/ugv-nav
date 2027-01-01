#pragma once

#include <memory>

#include <Eigen/Dense>

#include "control/condensed_qp.hpp"

namespace control {

struct QpSettings
{
  // The cap on the changes of the working set in one solve, which bounds its time. With a warm start, most solves need
  // one iteration. At the cap, the solution is the last point of the solver, which is not the optimum and can break
  // limits. The check of the controller rejects it (see QpCheckSettings).
  int max_iterations{ 500 };
};

// solved_inaccurate: the solver changed the same constraints again and again, and then ignored violations at the level
// of rounding.
enum class QpStatus { solved, solved_inaccurate, max_iterations, infeasible, failed };

// Whether the solver gave a point. The check can still reject it: is_usable(const SolverDiagnostics&) has the answer for
// the vehicle.
[[nodiscard]] constexpr auto is_usable(QpStatus status) -> bool
{
  return status == QpStatus::solved or status == QpStatus::solved_inaccurate or status == QpStatus::max_iterations;
}

auto to_string(QpStatus status) -> const char*;

struct QpResult
{
  QpStatus status{ QpStatus::failed };
  int iterations{};
  double objective{};
};

// Solves a CondensedQp with DAQP, a dual active-set method.
// - Each solve starts from the working set of the last one: the constraints that were active. The first solve, and each
//   solve after reset(), after a failure or after a change of a size of the problem, starts with all slacks at zero.
// - It allocates memory only when a size of the problem changes.
// - One instance serves one control loop. It is not thread-safe.
class QpSolver
{
public:
  QpSolver();
  ~QpSolver();
  QpSolver(QpSolver&&) noexcept;
  auto operator=(QpSolver&&) noexcept -> QpSolver&;
  QpSolver(const QpSolver&) = delete;
  auto operator=(const QpSolver&) -> QpSolver& = delete;

  // The status is `failed` for a problem with a value that is not a number, for a Hessian that is not positive definite,
  // and when DAQP gives up.
  auto solve(const CondensedQp& problem, const QpSettings& settings) -> QpResult;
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

}// namespace control
