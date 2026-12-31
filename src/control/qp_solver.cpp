#include "control/qp_solver.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

extern "C" {
#include <auxiliary.h>
#include <daqp.h>
#include <types.h>
}

namespace control {

namespace {
  using RowMatrix = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;

  auto daqp_settings(int max_iterations) -> DAQPSettings
  {
    DAQPSettings settings{};
    settings.primal_tol = DAQP_DEFAULT_PRIM_TOL;
    settings.dual_tol = DAQP_DEFAULT_DUAL_TOL;
    settings.zero_tol = DAQP_DEFAULT_ZERO_TOL;
    settings.pivot_tol = DAQP_DEFAULT_PIVOT_TOL;
    settings.progress_tol = DAQP_DEFAULT_PROG_TOL;
    settings.cycle_tol = DAQP_DEFAULT_CYCLE_TOL;
    settings.sing_tol = DAQP_DEFAULT_SING_TOL;
    settings.refactor_tol = DAQP_DEFAULT_REFACTOR_TOL;
    settings.rho_soft = DAQP_DEFAULT_RHO_SOFT;
    settings.fval_bound = DAQP_INF;
    settings.iter_limit = max_iterations + 1;// DAQP stops before the iteration of this number
    return settings;
  }

  // The entries of a triangle of size n, stored without the zeros.
  constexpr auto packed_size(int n) -> std::size_t { return static_cast<std::size_t>(n) * (static_cast<std::size_t>(n) + 1) / 2; }

  // Infinite bounds are allowed.
  auto has_only_numbers(const CondensedQp& problem) -> bool
  {
    const auto is_number = [](const QpRow& row) {
      return std::isfinite(row.first_coefficient) and std::isfinite(row.second_coefficient)
             and std::isfinite(row.slack_coefficient) and not std::isnan(row.lower) and not std::isnan(row.upper);
    };
    return problem.hessian.allFinite() and problem.gradient.allFinite() and problem.forms.allFinite()
           and not problem.input_lower.hasNaN() and not problem.input_upper.hasNaN()
           and std::isfinite(problem.slack_weight) and std::ranges::all_of(problem.rows, is_number);
  }

  auto bounds_cross(const CondensedQp& problem) -> bool
  {
    return (problem.input_lower.array() > problem.input_upper.array()).any()
           or std::ranges::any_of(problem.rows, [](const QpRow& row) { return row.lower > row.upper; });
  }

  auto to_status(int exit_flag, bool ignored_rounding) -> QpStatus
  {
    switch (exit_flag) {
    case DAQP_EXIT_OPTIMAL:
      return ignored_rounding ? QpStatus::solved_inaccurate : QpStatus::solved;
    case DAQP_EXIT_ITERLIMIT:
      return QpStatus::max_iterations;
    case DAQP_EXIT_INFEASIBLE:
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

// DAQP solves a least-distance problem: minimize |w|² subject to lower <= M w <= upper.
// - With H = R' R and v = R⁻ᵀ g, the change of variables is x = R⁻¹ (w − v), and a row a of the QP becomes a R⁻¹.
// - The slacks have a diagonal Hessian and no coupling to the inputs, so their part of R⁻¹ is a number.
// - M is not stored. DAQP asks for a row when the row enters the working set, and for the products of all rows with w. Both
//   come from the transformed expressions, of which there are few (see CondensedQp).
// - DAQP needs each row of M at length 1. `scaling` holds the factors.
// This is the workspace of DAQP, on memory of its own. The constraints are in the order inputs, slacks, rows.
struct QpSolver::Workspace
{
  int inputs{ -1 };
  int slacks{};
  int forms{};
  int rows{};
  bool warm{ false };

  Eigen::MatrixXd factor;// the lower triangle holds R'
  RowMatrix expressions;// each expression times R⁻¹. The inputs come first, so the top block is R⁻¹ itself.
  Eigen::VectorXd expression_values;// the expressions at the point that DAQP asks for
  double slack_inverse{};// the part of R⁻¹ of each slack

  // The rows of M that DAQP asked for in this solve. `row_solve` holds the solve that formed each row.
  RowMatrix formed_rows;
  std::vector<std::uint64_t> row_solve;
  std::uint64_t solve_number{};
  const CondensedQp* problem{};

  std::vector<double> packed_inverse, linear, scaling, upper, lower, products;
  std::vector<double> multiplier, next_multiplier, point, solution, factor_l, factor_d, scratch_x, scratch_z;
  std::vector<int> sense, working_set;
  DAQPSettings settings{};
  DAQPMOperator operations{};
  DAQPWorkspace daqp{};

  Eigen::VectorXd input_solution;
  Eigen::VectorXd slack_solution;
  Eigen::VectorXd multiplier_solution;

  [[nodiscard]] auto variables() const -> int { return inputs + slacks; }
  [[nodiscard]] auto constraints() const -> int { return variables() + rows; }
  [[nodiscard]] auto fits(const CondensedQp& qp) const -> bool
  {
    return inputs == qp.input_count() and slacks == qp.slack_count and forms == qp.form_count() and rows == qp.row_count();
  }

  void resize(const CondensedQp& qp);
  void start_cold();
  auto transform(const CondensedQp& qp) -> bool;
  void transform_simple_bounds(const CondensedQp& qp);
  void transform_rows(const CondensedQp& qp);
  void write_solution();
  auto form_row(int row, int* length) -> const double*;
  void multiply_rows(const double* w, double* values);
};

void QpSolver::Workspace::resize(const CondensedQp& qp)
{
  inputs = qp.input_count();
  slacks = qp.slack_count;
  forms = qp.form_count();
  rows = qp.row_count();
  const auto n = static_cast<std::size_t>(variables());
  const auto m = static_cast<std::size_t>(constraints());

  factor.setZero(inputs, inputs);
  expressions.setZero(inputs + forms, inputs);
  expression_values.setZero(inputs + forms);
  formed_rows.setZero(rows, variables());
  row_solve.assign(static_cast<std::size_t>(rows), 0);
  solve_number = 0;

  packed_inverse.assign(packed_size(variables()), 0.0);
  for (auto* vector : { &linear, &point, &solution }) { vector->assign(n, 0.0); }
  for (auto* vector : { &scaling, &upper, &lower }) { vector->assign(m, 0.0); }
  products.assign(static_cast<std::size_t>(rows), 0.0);
  // DAQP keeps at most one constraint more than there are variables.
  for (auto* vector : { &multiplier, &next_multiplier, &factor_d, &scratch_x, &scratch_z }) { vector->assign(n + 1, 0.0); }
  factor_l.assign(packed_size(variables() + 1), 0.0);
  working_set.assign(n + 1, 0);
  sense.assign(m, 0);

  operations = {};
  operations.data = this;
  operations.row = [](void* self, int row, int* length) -> const double* {
    return static_cast<Workspace*>(self)->form_row(row, length);
  };
  operations.product = [](void* self, const double* w, double* values) {
    static_cast<Workspace*>(self)->multiply_rows(w, values);
  };

  daqp = {};
  daqp.n = variables();
  daqp.m = constraints();
  daqp.ms = variables();
  daqp.dupper = upper.data();
  daqp.dlower = lower.data();
  daqp.Rinv = packed_inverse.data();
  daqp.v = linear.data();
  daqp.sense = sense.data();
  daqp.scaling = scaling.data();
  daqp.x = solution.data();
  daqp.lam = multiplier.data();
  daqp.lam_star = next_multiplier.data();
  daqp.u = point.data();
  daqp.L = factor_l.data();
  daqp.D = factor_d.data();
  daqp.xldl = scratch_x.data();
  daqp.zldl = scratch_z.data();
  daqp.WS = working_set.data();
  daqp.settings = &settings;
  daqp.Mu = products.data();
  daqp.Mop = &operations;

  input_solution.setZero(inputs);
  slack_solution.setZero(slacks);
  multiplier_solution.setZero(constraints());
}

void QpSolver::Workspace::start_cold()
{
  std::ranges::fill(sense, 0);
  std::fill_n(sense.begin() + inputs, slacks, DAQP_ACTIVE | DAQP_LOWER);
}

// False for a Hessian that is not positive definite.
auto QpSolver::Workspace::transform(const CondensedQp& qp) -> bool
{
  if (not(qp.slack_weight > 0.0)) { return false; }
  factor = qp.hessian;
  const Eigen::LLT<Eigen::Ref<Eigen::MatrixXd>> cholesky{ factor };
  if (cholesky.info() != Eigen::Success) { return false; }
  auto inverse = expressions.topRows(inputs);
  inverse.setIdentity();
  factor.triangularView<Eigen::Lower>().transpose().solveInPlace(inverse);
  if (forms > 0) {
    expressions.bottomRows(forms).noalias() = qp.forms.transpose() * inverse.triangularView<Eigen::Upper>();
  }
  slack_inverse = 1.0 / std::sqrt(qp.slack_weight);

  Eigen::Map<Eigen::VectorXd> v{ linear.data(), variables() };
  v.head(inputs).noalias() = inverse.triangularView<Eigen::Upper>().transpose() * qp.gradient;
  v.tail(slacks).setConstant(slack_inverse * qp.slack_weight);
  return true;
}

// The bounds of the inputs and of the slacks: rows of R⁻¹, packed, each at length 1.
void QpSolver::Workspace::transform_simple_bounds(const CondensedQp& qp)
{
  double* packed = packed_inverse.data();
  for (int i = 0; i < inputs; ++i) {
    const int length = inputs - i;
    const auto row = expressions.row(i).tail(length);
    const double scale = 1.0 / row.norm();
    const double shift = scale * row.dot(Eigen::Map<const Eigen::RowVectorXd>{ linear.data() + i, length });
    Eigen::Map<Eigen::RowVectorXd>{ packed, length } = scale * row;
    packed += variables() - i;// the entries of the slacks stay zero
    const auto index = static_cast<std::size_t>(i);
    scaling[index] = scale;
    upper[index] = qp.input_upper[i] >= qp_infinity ? qp_infinity : scale * qp.input_upper[i] + shift;
    lower[index] = qp.input_lower[i] <= -qp_infinity ? -qp_infinity : scale * qp.input_lower[i] + shift;
  }
  for (int i = inputs; i < variables(); ++i) {
    *packed = 1.0;
    packed += variables() - i;
    const auto index = static_cast<std::size_t>(i);
    scaling[index] = 1.0 / slack_inverse;
    upper[index] = qp_infinity;
    lower[index] = linear[index];
  }
}

// The length and the shift of each row. Rows with the same two expressions follow each other, and share their products.
void QpSolver::Workspace::transform_rows(const CondensedQp& qp)
{
  const Eigen::Map<const Eigen::VectorXd> v{ linear.data(), inputs };
  expression_values.noalias() = expressions * v;
  int first = QpRow::none;
  int second = QpRow::none;
  double first_squared = 0.0;
  double second_squared = 0.0;
  double product = 0.0;
  for (int r = 0; r < rows; ++r) {
    const auto& row = qp.rows[static_cast<std::size_t>(r)];
    if (row.first != first or row.second != second) {
      first = row.first;
      second = row.second;
      first_squared = expressions.row(first).squaredNorm();
      second_squared = second == QpRow::none ? 0.0 : expressions.row(second).squaredNorm();
      product = second == QpRow::none ? 0.0 : expressions.row(first).dot(expressions.row(second));
    }
    const double a = row.first_coefficient;
    const double b = row.second_coefficient;
    double squared_length = a * a * first_squared + b * b * second_squared + 2.0 * a * b * product;
    double shift = a * expression_values[first];
    if (second != QpRow::none) { shift += b * expression_values[second]; }
    if (row.slack != QpRow::none) {
      const double slack_entry = row.slack_coefficient * slack_inverse;
      squared_length += slack_entry * slack_entry;
      shift += slack_entry * linear[static_cast<std::size_t>(inputs + row.slack)];
    }
    const double scale = 1.0 / std::sqrt(squared_length);
    const auto index = static_cast<std::size_t>(variables() + r);
    scaling[index] = scale;
    upper[index] = row.upper >= qp_infinity ? qp_infinity : scale * (row.upper + shift);
    lower[index] = row.lower <= -qp_infinity ? -qp_infinity : scale * (row.lower + shift);
  }
}

// Row `row` of M. Its entries past `length` are zero.
auto QpSolver::Workspace::form_row(int row, int* length) -> const double*
{
  const auto index = static_cast<std::size_t>(row);
  const auto& terms = problem->rows[index];
  *length = terms.slack == QpRow::none ? inputs : inputs + terms.slack + 1;
  auto formed = formed_rows.row(row);
  if (row_solve[index] == solve_number) { return formed.data(); }

  row_solve[index] = solve_number;
  const double scale = scaling[static_cast<std::size_t>(variables()) + index];
  auto input_part = formed.head(inputs);
  if (terms.second == QpRow::none) {
    input_part = scale * terms.first_coefficient * expressions.row(terms.first);
  } else {
    input_part = scale * terms.first_coefficient * expressions.row(terms.first)
                 + scale * terms.second_coefficient * expressions.row(terms.second);
  }
  formed.tail(slacks).setZero();
  if (terms.slack != QpRow::none) { formed[inputs + terms.slack] = scale * terms.slack_coefficient * slack_inverse; }
  return formed.data();
}

// values = M w for all rows.
void QpSolver::Workspace::multiply_rows(const double* w, double* values)
{
  expression_values.noalias() = expressions * Eigen::Map<const Eigen::VectorXd>{ w, inputs };
  for (int r = 0; r < rows; ++r) {
    const auto& row = problem->rows[static_cast<std::size_t>(r)];
    double value = row.first_coefficient * expression_values[row.first];
    if (row.second != QpRow::none) { value += row.second_coefficient * expression_values[row.second]; }
    if (row.slack != QpRow::none) { value += row.slack_coefficient * slack_inverse * w[inputs + row.slack]; }
    values[r] = scaling[static_cast<std::size_t>(variables() + r)] * value;
  }
}

void QpSolver::Workspace::write_solution()
{
  ldp2qp_solution(&daqp);
  input_solution = Eigen::Map<const Eigen::VectorXd>{ solution.data(), inputs };
  slack_solution = Eigen::Map<const Eigen::VectorXd>{ solution.data() + inputs, slacks };
  multiplier_solution.setZero();
  for (int i = 0; i < daqp.n_active; ++i) { multiplier_solution[daqp.WS[i]] = daqp.lam_star[i]; }
}

QpSolver::QpSolver() : workspace_{ std::make_unique<Workspace>() } {}
QpSolver::~QpSolver() = default;
QpSolver::QpSolver(QpSolver&&) noexcept = default;
auto QpSolver::operator=(QpSolver&&) noexcept -> QpSolver& = default;

void QpSolver::reset() { workspace_->warm = false; }

auto QpSolver::solve(const CondensedQp& problem, const QpSettings& settings) -> QpResult
{
  auto& work = *workspace_;
  const bool start_warm = work.warm and work.fits(problem);
  work.warm = false;
  if (not has_only_numbers(problem)) { return {}; }
  if (bounds_cross(problem)) { return { .status = QpStatus::infeasible }; }
  if (not work.fits(problem)) { work.resize(problem); }
  if (not work.transform(problem)) { return {}; }

  work.problem = &problem;
  ++work.solve_number;
  work.transform_simple_bounds(problem);
  work.transform_rows(problem);
  if (not start_warm) { work.start_cold(); }

  work.settings = daqp_settings(settings.max_iterations);
  work.daqp.state = DAQP_STATE_RINV_NORMALIZED;
  // The point at the cap, when no iteration came to a point of its own: the optimum without constraints.
  std::ranges::fill(work.point, 0.0);
  daqp_reactivate_constraints(&work.daqp);
  const int exit_flag = daqp_ldp(&work.daqp);
  work.write_solution();
  work.problem = nullptr;

  QpResult result{ .status = to_status(exit_flag, (work.daqp.state & DAQP_STATE_NOISE_FLOOR) != 0),
    .iterations = std::min(work.daqp.iterations, settings.max_iterations),
    .objective = 0.5
                 * (Eigen::Map<const Eigen::VectorXd>{ work.point.data(), work.variables() }.squaredNorm()
                    - Eigen::Map<const Eigen::VectorXd>{ work.linear.data(), work.variables() }.squaredNorm()) };
  if (is_usable(result.status) and not(work.input_solution.allFinite() and work.slack_solution.allFinite())) {
    result.status = QpStatus::failed;
  }
  work.warm = is_usable(result.status);
  return result;
}

auto QpSolver::inputs() const -> const Eigen::VectorXd& { return workspace_->input_solution; }
auto QpSolver::slacks() const -> const Eigen::VectorXd& { return workspace_->slack_solution; }
auto QpSolver::multipliers() const -> const Eigen::VectorXd& { return workspace_->multiplier_solution; }

}// namespace control
