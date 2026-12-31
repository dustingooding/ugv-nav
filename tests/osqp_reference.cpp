#include "osqp_reference.hpp"

#include <memory>
#include <vector>

#include <osqp.h>

namespace reference {

namespace {
  // Owns CSC arrays in the index and float types of OSQP. Gives them as a non-owning OSQPCscMatrix view.
  class CscMatrix
  {
  public:
    explicit CscMatrix(Eigen::SparseMatrix<double> matrix)
    {
      matrix.makeCompressed();
      values_.assign(matrix.valuePtr(), matrix.valuePtr() + matrix.nonZeros());
      inner_.assign(matrix.innerIndexPtr(), matrix.innerIndexPtr() + matrix.nonZeros());
      outer_.assign(matrix.outerIndexPtr(), matrix.outerIndexPtr() + matrix.cols() + 1);
      OSQPCscMatrix_set_data(&view_,
        matrix.rows(),
        matrix.cols(),
        static_cast<OSQPInt>(values_.size()),
        values_.data(),
        inner_.data(),
        outer_.data());
    }

    CscMatrix(const CscMatrix&) = delete;
    auto operator=(const CscMatrix&) -> CscMatrix& = delete;

    [[nodiscard]] auto get() const -> const OSQPCscMatrix* { return &view_; }

  private:
    std::vector<OSQPFloat> values_;
    std::vector<OSQPInt> inner_;
    std::vector<OSQPInt> outer_;
    OSQPCscMatrix view_{};
  };

  struct SolverDeleter
  {
    void operator()(OSQPSolver* solver) const { osqp_cleanup(solver); }
  };

  auto accurate_settings() -> OSQPSettings
  {
    OSQPSettings settings;
    osqp_set_default_settings(&settings);
    settings.verbose = 0;
    settings.max_iter = 400000;
    settings.eps_abs = 1e-7;
    settings.eps_rel = 1e-7;
    settings.polishing = 1;
    return settings;
  }
}// namespace

auto solve_with_osqp(const SparseQp& problem) -> SparseSolution
{
  const CscMatrix hessian{ Eigen::SparseMatrix<double>{ problem.hessian.triangularView<Eigen::Upper>() } };
  const CscMatrix constraints{ problem.constraints };
  auto settings = accurate_settings();
  OSQPSolver* raw_solver = nullptr;
  const OSQPInt setup_error = osqp_setup(&raw_solver,
    hessian.get(),
    problem.gradient.data(),
    constraints.get(),
    problem.lower.data(),
    problem.upper.data(),
    problem.lower.size(),
    problem.gradient.size(),
    &settings);
  const std::unique_ptr<OSQPSolver, SolverDeleter> solver{ raw_solver };
  SparseSolution result{ .solved = false, .solution = Eigen::VectorXd::Zero(problem.gradient.size()) };
  if (setup_error != 0 or osqp_solve(solver.get()) != 0) { return result; }
  result.solved = solver->info->status_val == OSQP_SOLVED;
  result.solution = Eigen::Map<const Eigen::VectorXd>(solver->solution->x, problem.gradient.size());
  return result;
}

}// namespace reference
