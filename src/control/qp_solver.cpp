#include "control/qp_solver.hpp"

#include <cstddef>
#include <span>

namespace control {

namespace {
  // The largest violation of a limit that the solver leaves: a hundredth of the tolerance `move` of the check.
  constexpr double largest_violation = 1e-7;

  auto as_writable_span(Eigen::VectorXd& vector) -> std::span<double>
  {
    return { vector.data(), static_cast<std::size_t>(vector.size()) };
  }

  auto to_status(merit::SolverStatus status) -> QpStatus
  {
    switch (status) {
    case merit::SolverStatus::solved:
      return QpStatus::solved;
    case merit::SolverStatus::iteration_limit:
      return QpStatus::max_iterations;
    case merit::SolverStatus::infeasible:
      return QpStatus::infeasible;
    case merit::SolverStatus::invalid_call:
    case merit::SolverStatus::not_convex:
    case merit::SolverStatus::invalid_data:
    case merit::SolverStatus::too_large:
      return QpStatus::failed;
    }
    return QpStatus::failed;
  }

  auto objective(const CondensedQp& problem, const Eigen::VectorXd& u, const Eigen::VectorXd& s) -> double
  {
    double twice_quadratic = 0.0;// u' H u
    for (Eigen::Index column = 0; column < u.size(); ++column) {
      const auto below = u.size() - column - 1;
      twice_quadratic += u[column]
                         * (problem.hessian(column, column) * u[column]
                            + 2.0 * problem.hessian.col(column).tail(below).dot(u.tail(below)));
    }
    return 0.5 * twice_quadratic + problem.gradient.dot(u) + problem.slack_weight * (s.sum() + 0.5 * s.squaredNorm());
  }
}// namespace

auto to_string(QpStatus status) -> const char*
{
  switch (status) {
  case QpStatus::solved:
    return "solved";
  case QpStatus::max_iterations:
    return "max iterations";
  case QpStatus::infeasible:
    return "infeasible";
  case QpStatus::failed:
    return "failed";
  }
  return "unknown";
}

void QpSolver::resize(const CondensedQp& problem)
{
  sizes_ = merit_sizes(problem);
  solver_.emplace(sizes_);
  inputs_.setZero(problem.input_count());
  slacks_.setZero(problem.slack_count);
  multipliers_.setZero(problem.variable_count() + problem.row_count());
}

auto QpSolver::solve(const CondensedQp& problem, const QpSettings& settings) -> QpResult
{
  if (not solver_ or not are_equal(merit_sizes(problem), sizes_)) { resize(problem); }
  if (not warm_) { multipliers_.setZero(); }

  const auto solved = solver_->solve(problem_.convert(problem),
    { .inputs = as_writable_span(inputs_), .slacks = as_writable_span(slacks_), .multipliers = as_writable_span(multipliers_) },
    { .max_iterations = settings.max_iterations, .violation = largest_violation });
  const auto status = to_status(solved.status);
  warm_ = is_usable(status);
  return { .status = status,
    .iterations = solved.iterations,
    .objective = warm_ ? objective(problem, inputs_, slacks_) : 0.0 };
}

}// namespace control
