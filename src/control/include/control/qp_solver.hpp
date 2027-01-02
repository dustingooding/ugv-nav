#pragma once

#include <optional>

#include <Eigen/Dense>
#include <merit/merit.hpp>

#include "control/condensed_qp.hpp"
#include "control/merit_problem.hpp"

namespace control {

struct QpSettings
{
  // The cap on the changes of the working set in one solve, which bounds its time. With a warm start, most solves need
  // one iteration. At the cap, the solution is the optimum of the limits that the solver took so far, and it breaks
  // others. The check of the controller rejects it (see QpCheckSettings).
  int max_iterations{ 500 };
};

enum class QpStatus { solved, max_iterations, infeasible, failed };

// Whether the solver gave a point. The check can still reject it: is_usable(const SolverDiagnostics&) has the answer for
// the vehicle.
[[nodiscard]] constexpr auto is_usable(QpStatus status) -> bool
{
  return status == QpStatus::solved or status == QpStatus::max_iterations;
}

auto to_string(QpStatus status) -> const char*;

struct QpResult
{
  QpStatus status{ QpStatus::failed };
  int iterations{};
  double objective{};
};

// Solves a CondensedQp with the solver of merit, a dual active-set method in Ada/SPARK.
// - Each solve starts from the multipliers of the last one. The first solve, and each solve after reset(), after a failure
//   or after a change of a size of the problem, starts with zero multipliers, which puts all slacks at zero.
// - It allocates memory only when a size of the problem changes.
// - One instance serves one control loop. It is not thread-safe.
class QpSolver
{
public:
  // The status is `failed` for a problem with a value that is not a number, for a Hessian that is not positive definite,
  // and for values that are too large for merit.
  auto solve(const CondensedQp& problem, const QpSettings& settings) -> QpResult;
  // Forgets the multipliers, so the next solve starts cold.
  void reset() { warm_ = false; }

  // The solution of the last solve. It is finite when the status is usable.
  [[nodiscard]] auto inputs() const -> const Eigen::VectorXd& { return inputs_; }
  [[nodiscard]] auto slacks() const -> const Eigen::VectorXd& { return slacks_; }
  // The multipliers of the last solve: of the inputs, then of the slacks, then of the rows. A multiplier is positive at an
  // upper bound, negative at a lower bound, and zero for a constraint that is not active.
  [[nodiscard]] auto multipliers() const -> const Eigen::VectorXd& { return multipliers_; }

private:
  void resize(const CondensedQp& problem);

  merit::Sizes sizes_;
  std::optional<merit::Solver> solver_;
  MeritProblem problem_;
  bool warm_{ false };
  Eigen::VectorXd inputs_;
  Eigen::VectorXd slacks_;
  Eigen::VectorXd multipliers_;
};

}// namespace control
