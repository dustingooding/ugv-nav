#pragma once

#include <array>
#include <optional>
#include <vector>

#include <Eigen/Dense>
#include <merit.hpp>

#include "control/condensed_qp.hpp"
#include "control/qp_solver.hpp"

namespace control {

// The check of each solution of the QP solver, for reports only: the controller uses a rejected solution as any other.
// `move` and `distance` are the tolerances of merit: a problem whose limits differ from the given ones by at most `move`
// has its optimum within `distance` of an accepted solution.
struct QpCheckSettings
{
  bool enabled{ true };
  double move{ 1e-5 };// in the unit of each limit: m/s², m/s, rad, and rad/s for a skid-steer
  double distance{ 1e-6 };// the Euclidean norm over all inputs and slacks
};

// The answer of a solver. It refers to vectors of the caller. The multipliers are in the order of QpSolver::multipliers().
struct QpSolution
{
  const Eigen::VectorXd& inputs;
  const Eigen::VectorXd& slacks;
  const Eigen::VectorXd& multipliers;
};

// Gives a CondensedQp and a solution to the proven checker of merit.
// - A multiplier near zero, with the sign of a limit that does not exist, counts as zero. DAQP accepts such a sign within
//   its tolerance, and merit does not. The statement of merit holds for any multipliers, so an accepted solution is right.
// - It allocates memory only when a size of the problem changes.
// - One instance serves one control loop. It is not thread-safe.
class QpChecker
{
public:
  auto verify(const CondensedQp& problem, const QpSolution& solution, const QpCheckSettings& tolerances)
    -> merit::Result;

private:
  void resize(const CondensedQp& problem);
  [[nodiscard]] auto fits(const CondensedQp& problem) const -> bool;
  void copy_multipliers(const CondensedQp& problem, const Eigen::VectorXd& multipliers);

  merit::Sizes sizes_;
  std::optional<merit::Checker> checker_;
  Eigen::VectorXd input_lower_;
  Eigen::VectorXd input_upper_;
  std::vector<merit::Row> rows_;
  Eigen::VectorXd multipliers_;
};

// The results of many checks.
class QpCheckTally
{
public:
  void add(QpStatus solver, const merit::Result& result);

  [[nodiscard]] auto count(QpStatus solver, merit::Status check) const -> long;
  [[nodiscard]] auto checked() const -> long;
  [[nodiscard]] auto rejected() const -> long;
  [[nodiscard]] auto longest_rejected_run() const -> long { return longest_rejected_run_; }

  // Among the solutions that the solver calls solved, and that the checker could measure:
  [[nodiscard]] auto largest_residual_squared() const -> double { return largest_residual_squared_; }
  [[nodiscard]] auto largest_move() const -> double { return largest_move_; }
  [[nodiscard]] auto largest_distance() const -> double { return largest_distance_; }

private:
  static constexpr std::size_t solver_statuses = 5;
  static constexpr std::size_t check_statuses = 6;

  std::array<std::array<long, check_statuses>, solver_statuses> counts_{};
  long rejected_run_{};
  long longest_rejected_run_{};
  double largest_residual_squared_{};
  double largest_move_{};
  double largest_distance_{};
};

auto to_string(merit::Status status) -> const char*;

}// namespace control
