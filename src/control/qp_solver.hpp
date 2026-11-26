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
  // Bounded-iteration, no-polish defaults for a deterministic real-time WCET. With warm starting the solve converges
  // in ~75 iterations, so the cap rarely bites; when it does the capped (warm-started) solution is still usable, which
  // is the real-time-iteration trade. Polish is a variable-time post-solve refinement control does not need.
  int max_iterations{ 100 };
  double absolute_tolerance{ 1e-3 };
  double relative_tolerance{ 1e-3 };
  bool polish{ false };
  // Adaptive rho periodically re-factorizes mid-solve (a potential tail spike), but on this host that variability is
  // dominated by OS/microarch noise anyway, and fixing rho measurably hurt the coupled (skid-steer) solution — so on.
  bool adaptive_rho{ true };
};

enum class QpStatus { solved, solved_inaccurate, max_iterations, infeasible, failed };

struct QpResult
{
  QpStatus status{ QpStatus::failed };
  Eigen::VectorXd solution;
  int iterations{};
  double setup_time_ms{};// KKT factorization — currently redone every call; the target of build-once/update-in-place
  double solve_time_ms{};// the ADMM iterations only
  double objective{};
};

inline constexpr double qp_infinity = 1e30;

[[nodiscard]] constexpr auto is_usable(QpStatus status) -> bool
{
  return status == QpStatus::solved or status == QpStatus::solved_inaccurate or status == QpStatus::max_iterations;
}

auto to_string(QpStatus status) -> const char*;

// A persistent OSQP solver. It factorizes once per problem structure; while the sparsity pattern of the Hessian and
// constraints is unchanged (the usual case for a fixed horizon and model) it updates values in place and skips the
// symbolic factorization and the per-cycle allocation. The pattern or settings changing triggers a one-time re-setup.
// Not thread-safe; one instance per control loop.
class QpSolver
{
public:
  QpSolver();
  ~QpSolver();
  QpSolver(QpSolver&&) noexcept;
  auto operator=(QpSolver&&) noexcept -> QpSolver&;
  QpSolver(const QpSolver&) = delete;
  auto operator=(const QpSolver&) -> QpSolver& = delete;

  auto solve(const QpProblem& problem, const QpSettings& settings, const std::optional<Eigen::VectorXd>& warm_start)
    -> QpResult;
  // Forgets the factorization so the next solve re-sets up (e.g. after a structural change).
  void reset();

private:
  struct State;
  std::unique_ptr<State> state_;
};

// One-shot convenience solve (sets up and tears down each call). Used by tests; the control loop uses QpSolver.
auto solve_qp(const QpProblem& problem,
  const QpSettings& settings,
  const std::optional<Eigen::VectorXd>& warm_start = std::nullopt) -> QpResult;

}// namespace control
