#pragma once

#include <memory>
#include <optional>

#include <Eigen/Dense>
#include <Eigen/Sparse>

namespace control {

// minimize 1/2 x' H x + g' x  subject to  lower <= C x <= upper
struct QpProblem
{
  Eigen::SparseMatrix<double> hessian;
  Eigen::VectorXd gradient;
  Eigen::SparseMatrix<double> constraints;
  Eigen::VectorXd lower;
  Eigen::VectorXd upper;
};

struct QpSettings
{
  // Defaults for a deterministic real-time WCET: a limit on iterations and no polish.
  // - With warm starting, a solve converges in about 30 to 60 iterations, so the limit seldom applies. When it applies, the
  //   warm-started solution is still usable. This is the real-time-iteration trade.
  // - Polish is a refinement after the solve with a variable time. The controller does not need it.
  // - A warm start that is within the tolerance stops at the first check. At a high control rate each solve changes
  //   the problem by less than a loose tolerance, so the solution lags the problem. 1e-4 holds the tracking at 1 kHz
  //   to that at 100 Hz.
  int max_iterations{ 100 };
  double absolute_tolerance{ 1e-4 };
  double relative_tolerance{ 1e-4 };
  bool polish{ false };
  // Adaptive rho re-factorizes the KKT system during some solves, which can make a slow solve. It is on because it
  // gives a better solution for the coupled limits of the skid-steer (see DESIGN.md, decision log).
  bool adaptive_rho{ true };
};

enum class QpStatus { solved, solved_inaccurate, max_iterations, infeasible, failed };

struct QpResult
{
  QpStatus status{ QpStatus::failed };
  Eigen::VectorXd solution;
  int iterations{};
  double setup_time_ms{};// KKT factorization: a full setup, or the numeric re-factorization of an in-place update
  double solve_time_ms{};// the ADMM iterations only
  double objective{};
};

inline constexpr double qp_infinity = 1e30;

[[nodiscard]] constexpr auto is_usable(QpStatus status) -> bool
{
  return status == QpStatus::solved or status == QpStatus::solved_inaccurate or status == QpStatus::max_iterations;
}

auto to_string(QpStatus status) -> const char*;

// A persistent OSQP solver. It factorizes once for each problem structure. While the sparsity pattern of the Hessian
// and constraints stays the same (the usual case for a fixed horizon and model), it updates the values in place. This
// skips the symbolic factorization and the allocation at each cycle. A change of pattern or settings causes one new
// setup. One instance serves one control loop. It is not thread-safe.
class QpSolver
{
public:
  QpSolver();
  ~QpSolver();
  QpSolver(QpSolver&&) noexcept;
  auto operator=(QpSolver&&) noexcept -> QpSolver&;
  QpSolver(const QpSolver&) = delete;
  auto operator=(const QpSolver&) -> QpSolver& = delete;

  // A usable result has a finite solution. The status is `failed` for a problem with a value that is not finite, and when
  // OSQP reports an error. The next solve then does a full setup, so nothing of the failed one reaches it.
  auto solve(const QpProblem& problem, const QpSettings& settings, const std::optional<Eigen::VectorXd>& warm_start)
    -> QpResult;
  // Clears the factorization, so the next solve does a full setup (for example after a structural change).
  void reset();

private:
  auto fail() -> QpResult;

  struct State;
  std::unique_ptr<State> state_;
};

// One-shot solve: sets up and tears down the solver at each call. Tests use it. The control loop uses QpSolver.
auto solve_qp(const QpProblem& problem,
  const QpSettings& settings,
  const std::optional<Eigen::VectorXd>& warm_start = std::nullopt) -> QpResult;

}// namespace control
