#include "control/qp_solver.hpp"

#include <memory>
#include <vector>

#include <osqp.h>

namespace control {

namespace {
  // Owns CSC arrays in the index and float types of OSQP. Gives them as a non-owning OSQPCscMatrix view.
  class CscMatrix
  {
  public:
    explicit CscMatrix(const Eigen::SparseMatrix<double>& matrix)
    {
      Eigen::SparseMatrix<double> compressed = matrix;
      compressed.makeCompressed();
      rows_ = compressed.rows();
      cols_ = compressed.cols();
      values_.assign(compressed.valuePtr(), compressed.valuePtr() + compressed.nonZeros());
      inner_.assign(compressed.innerIndexPtr(), compressed.innerIndexPtr() + compressed.nonZeros());
      outer_.assign(compressed.outerIndexPtr(), compressed.outerIndexPtr() + cols_ + 1);
      OSQPCscMatrix_set_data(
        &view_, rows_, cols_, static_cast<OSQPInt>(values_.size()), values_.data(), inner_.data(), outer_.data());
    }

    CscMatrix(const CscMatrix&) = delete;
    auto operator=(const CscMatrix&) -> CscMatrix& = delete;

    [[nodiscard]] auto get() -> OSQPCscMatrix* { return &view_; }
    [[nodiscard]] auto values() -> OSQPFloat* { return values_.data(); }
    [[nodiscard]] auto nnz() const -> OSQPInt { return static_cast<OSQPInt>(values_.size()); }
    [[nodiscard]] auto inner() const -> const std::vector<OSQPInt>& { return inner_; }
    [[nodiscard]] auto outer() const -> const std::vector<OSQPInt>& { return outer_; }

    // True when the nonzero positions are the same as the cached pattern. Then OSQP updates the values and keeps the
    // symbolic factorization.
    [[nodiscard]] auto pattern_matches(const std::vector<OSQPInt>& inner, const std::vector<OSQPInt>& outer) const -> bool
    {
      return inner_ == inner and outer_ == outer;
    }

  private:
    OSQPInt rows_{};
    OSQPInt cols_{};
    std::vector<OSQPFloat> values_;
    std::vector<OSQPInt> inner_;
    std::vector<OSQPInt> outer_;
    OSQPCscMatrix view_{};
  };

  auto is_finite(const QpProblem& problem) -> bool
  {
    return problem.hessian.coeffs().allFinite() and problem.constraints.coeffs().allFinite()
           and problem.gradient.allFinite() and problem.lower.allFinite() and problem.upper.allFinite();
  }

  struct SolverDeleter
  {
    void operator()(OSQPSolver* solver) const { osqp_cleanup(solver); }
  };
  using SolverHandle = std::unique_ptr<OSQPSolver, SolverDeleter>;

  auto to_osqp_settings(const QpSettings& settings) -> OSQPSettings
  {
    OSQPSettings osqp_settings;
    osqp_set_default_settings(&osqp_settings);
    osqp_settings.verbose = 0;
    osqp_settings.warm_starting = 1;
    osqp_settings.max_iter = settings.max_iterations;
    osqp_settings.eps_abs = settings.absolute_tolerance;
    osqp_settings.eps_rel = settings.relative_tolerance;
    osqp_settings.polishing = settings.polish ? 1 : 0;
    osqp_settings.adaptive_rho = settings.adaptive_rho ? 1 : 0;
    return osqp_settings;
  }

  auto settings_match(const QpSettings& a, const QpSettings& b) -> bool
  {
    return a.max_iterations == b.max_iterations and a.absolute_tolerance == b.absolute_tolerance
           and a.relative_tolerance == b.relative_tolerance and a.polish == b.polish and a.adaptive_rho == b.adaptive_rho;
  }

  auto to_status(OSQPInt status) -> QpStatus
  {
    switch (status) {
    case OSQP_SOLVED:
      return QpStatus::solved;
    case OSQP_SOLVED_INACCURATE:
      return QpStatus::solved_inaccurate;
    case OSQP_MAX_ITER_REACHED:
      return QpStatus::max_iterations;
    case OSQP_PRIMAL_INFEASIBLE:
    case OSQP_PRIMAL_INFEASIBLE_INACCURATE:
    case OSQP_DUAL_INFEASIBLE:
    case OSQP_DUAL_INFEASIBLE_INACCURATE:
      return QpStatus::infeasible;
    default:
      return QpStatus::failed;
    }
  }
}// namespace

auto to_string(QpStatus status) -> const char*
{
  switch (status) {
  case QpStatus::solved:
    return "solved";
  case QpStatus::solved_inaccurate:
    return "solved (inaccurate)";
  case QpStatus::max_iterations:
    return "max iterations";
  case QpStatus::infeasible:
    return "infeasible";
  case QpStatus::failed:
    return "failed";
  }
  return "unknown";
}

struct QpSolver::State
{
  SolverHandle solver;
  std::vector<OSQPInt> hessian_inner;
  std::vector<OSQPInt> hessian_outer;
  std::vector<OSQPInt> constraint_inner;
  std::vector<OSQPInt> constraint_outer;
  OSQPInt variables{};
  OSQPInt rows{};
  QpSettings settings{};
  bool ready{ false };
};

QpSolver::QpSolver() : state_{ std::make_unique<State>() } {}
QpSolver::~QpSolver() = default;
QpSolver::QpSolver(QpSolver&&) noexcept = default;
auto QpSolver::operator=(QpSolver&&) noexcept -> QpSolver& = default;

void QpSolver::reset()
{
  state_->solver.reset();
  state_->ready = false;
}

auto QpSolver::fail() -> QpResult
{
  reset();
  return QpResult{};
}

auto QpSolver::solve(const QpProblem& problem, const QpSettings& settings, const std::optional<Eigen::VectorXd>& warm_start)
  -> QpResult
{
  const Eigen::SparseMatrix<double> upper_hessian = problem.hessian.triangularView<Eigen::Upper>();
  CscMatrix hessian{ upper_hessian };
  CscMatrix constraints{ problem.constraints };
  const auto variables = static_cast<OSQPInt>(problem.gradient.size());
  const auto rows = static_cast<OSQPInt>(problem.lower.size());

  if (not is_finite(problem)) { return fail(); }

  const bool structure_changed =
    not state_->ready or variables != state_->variables or rows != state_->rows
    or not settings_match(settings, state_->settings)
    or not hessian.pattern_matches(state_->hessian_inner, state_->hessian_outer)
    or not constraints.pattern_matches(state_->constraint_inner, state_->constraint_outer);

  if (structure_changed) {
    auto osqp_settings = to_osqp_settings(settings);
    OSQPSolver* raw_solver = nullptr;
    const OSQPInt setup_error = osqp_setup(&raw_solver,
      hessian.get(),
      problem.gradient.data(),
      constraints.get(),
      problem.lower.data(),
      problem.upper.data(),
      rows,
      variables,
      &osqp_settings);
    state_->solver.reset(raw_solver);
    if (setup_error != 0) { return fail(); }
    state_->hessian_inner = hessian.inner();
    state_->hessian_outer = hessian.outer();
    state_->constraint_inner = constraints.inner();
    state_->constraint_outer = constraints.outer();
    state_->variables = variables;
    state_->rows = rows;
    state_->settings = settings;
    state_->ready = true;
  } else {
    // Same structure: write the new values into the existing factorization workspace. This needs no allocation and no
    // symbolic re-ordering.
    const OSQPInt matrix_error = osqp_update_data_mat(state_->solver.get(),
      hessian.values(),
      nullptr,
      hessian.nnz(),
      constraints.values(),
      nullptr,
      constraints.nnz());
    if (matrix_error != 0) { return fail(); }
    const OSQPInt vector_error =
      osqp_update_data_vec(state_->solver.get(), problem.gradient.data(), problem.lower.data(), problem.upper.data());
    if (vector_error != 0) { return fail(); }
  }

  OSQPSolver* solver = state_->solver.get();
  if (warm_start and warm_start->size() == problem.gradient.size()) {
    osqp_warm_start(solver, warm_start->data(), nullptr);
  }
  if (osqp_solve(solver) != 0) { return fail(); }

  const auto* info = solver->info;
  QpResult result;
  result.status = to_status(info->status_val);
  result.iterations = static_cast<int>(info->iter);
  // Factorization time for both paths: a full setup, or the numeric re-factorization in an in-place update.
  result.setup_time_ms = (info->setup_time + info->update_time) * 1000.0;
  result.solve_time_ms = info->solve_time * 1000.0;
  result.objective = info->obj_val;
  result.solution = Eigen::Map<const Eigen::VectorXd>(solver->solution->x, problem.gradient.size());
  if (is_usable(result.status) and not result.solution.allFinite()) { return fail(); }
  return result;
}

auto solve_qp(const QpProblem& problem, const QpSettings& settings, const std::optional<Eigen::VectorXd>& warm_start)
  -> QpResult
{
  QpSolver solver;
  return solver.solve(problem, settings, warm_start);
}

}// namespace control
