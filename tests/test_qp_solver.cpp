#include <catch2/catch_approx.hpp>
#include <catch2/catch_template_test_macros.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <random>
#include <tuple>
#include <vector>

#include "allocation_count.hpp"
#include "control/qp_solver.hpp"
#include "daqp_reference.hpp"

using Catch::Approx;

namespace {
using Solvers = std::tuple<control::QpSolver, reference::DaqpSolver>;

constexpr double not_a_number = std::numeric_limits<double>::quiet_NaN();
constexpr double infinity = std::numeric_limits<double>::infinity();

// minimize 1/2 |u|² − 2 u0 − 2 u1 with 0 <= u <= 1.5 and u0 + u1 <= 2: the optimum is (1, 1).
auto small_problem() -> control::CondensedQp
{
  return { .hessian = Eigen::Matrix2d::Identity(),
    .gradient = Eigen::Vector2d{ -2.0, -2.0 },
    .input_lower = Eigen::Vector2d::Zero(),
    .input_upper = Eigen::Vector2d::Constant(1.5),
    .forms = Eigen::MatrixXd::Zero(2, 0),
    .rows = { { .first = 0, .first_coefficient = 1.0, .second = 1, .second_coefficient = 1.0, .upper = 2.0 } } };
}

// The same with a soft row u0 + u1 <= bound + s.
auto soft_problem(double bound, double slack_weight) -> control::CondensedQp
{
  auto problem = small_problem();
  problem.slack_count = 1;
  problem.slack_weight = slack_weight;
  problem.rows.front().slack = 0;
  problem.rows.front().slack_coefficient = -1.0;
  problem.rows.front().upper = bound;
  return problem;
}

// A problem with the structure of the MPC: rows of two shared expressions with a slack, and a few hard ones that u = 0
// meets.
auto random_problem(std::mt19937& random, double tightness) -> control::CondensedQp
{
  constexpr int inputs = 12;
  constexpr int forms = 8;
  constexpr int slacks = 6;
  constexpr int rows = 80;
  std::normal_distribution<double> normal;
  std::uniform_real_distribution<double> uniform{ 0.0, 1.0 };
  const auto draw = [&](int row_count, int column_count) {
    return Eigen::MatrixXd{ Eigen::MatrixXd::NullaryExpr(row_count, column_count, [&] { return normal(random); }) };
  };
  const auto pick = [&](int count) { return std::uniform_int_distribution<int>{ 0, count - 1 }(random); };

  const Eigen::MatrixXd root = draw(inputs, inputs);
  control::CondensedQp problem{ .hessian = root * root.transpose() + 0.1 * Eigen::MatrixXd::Identity(inputs, inputs),
    .gradient = 10.0 * draw(inputs, 1),
    .input_lower = Eigen::VectorXd::Constant(inputs, -1.0),
    .input_upper = Eigen::VectorXd::Constant(inputs, 1.0),
    .forms = draw(inputs, forms),
    .rows = {},
    .slack_count = slacks,
    .slack_weight = 100.0 };
  for (int r = 0; r < rows; ++r) {
    const bool soft = r % 8 != 0;
    control::QpRow row{ .first = pick(inputs),
      .first_coefficient = normal(random),
      .second = r % 5 == 0 ? control::QpRow::none : inputs + pick(forms),
      .second_coefficient = normal(random) };
    const double bound = (soft ? uniform(random) - 0.5 : uniform(random)) / tightness;
    if (soft) { row.slack = pick(slacks); }
    if (r % 2 == 0) {
      row.upper = bound;
      row.slack_coefficient = soft ? -1.0 : 0.0;
    } else {
      row.lower = -bound;
      row.slack_coefficient = soft ? 1.0 : 0.0;
    }
    problem.rows.push_back(row);
  }
  return problem;
}

// How far a solution is from the optimality conditions of the problem. For a strictly convex problem, all of them at zero
// prove the optimum, whatever the solver reports.
struct Optimality
{
  double stationarity{};// the gradient of the Lagrangian
  double violation{};// of the constraints
  double complementarity{};// a multiplier of a constraint that is not at its bound
};

template<typename Solver> auto optimality(const control::CondensedQp& problem, const Solver& solver) -> Optimality
{
  const int inputs = problem.input_count();
  const Eigen::VectorXd& u = solver.inputs();
  const Eigen::VectorXd& s = solver.slacks();
  const Eigen::VectorXd& multipliers = solver.multipliers();
  Eigen::VectorXd expressions(inputs + problem.form_count());
  expressions << u, problem.forms.transpose() * u;

  Eigen::VectorXd input_gradient =
    problem.hessian.selfadjointView<Eigen::Lower>() * u + problem.gradient + multipliers.head(inputs);
  Eigen::VectorXd slack_gradient =
    problem.slack_weight * (s.array() + 1.0).matrix() + multipliers.segment(inputs, problem.slack_count);
  Optimality result;
  const auto check = [&](double value, double lower, double upper, double multiplier) {
    result.violation = std::max({ result.violation, lower - value, value - upper });
    if (multiplier > 0.0) { result.complementarity = std::max(result.complementarity, multiplier * std::abs(upper - value)); }
    if (multiplier < 0.0) { result.complementarity = std::max(result.complementarity, -multiplier * std::abs(value - lower)); }
  };
  const auto add_gradient = [&](int expression, double amount) {
    if (expression < inputs) {
      input_gradient[expression] += amount;
    } else {
      input_gradient += amount * problem.forms.col(expression - inputs);
    }
  };
  for (int i = 0; i < inputs; ++i) { check(u[i], problem.input_lower[i], problem.input_upper[i], multipliers[i]); }
  for (int i = 0; i < problem.slack_count; ++i) { check(s[i], 0.0, infinity, multipliers[inputs + i]); }
  for (int r = 0; r < problem.row_count(); ++r) {
    const auto& row = problem.rows[static_cast<std::size_t>(r)];
    const double multiplier = multipliers[problem.variable_count() + r];
    double value = row.first_coefficient * expressions[row.first];
    add_gradient(row.first, multiplier * row.first_coefficient);
    if (row.second != control::QpRow::none) {
      value += row.second_coefficient * expressions[row.second];
      add_gradient(row.second, multiplier * row.second_coefficient);
    }
    if (row.slack != control::QpRow::none) {
      value += row.slack_coefficient * s[row.slack];
      slack_gradient[row.slack] += multiplier * row.slack_coefficient;
    }
    check(value, row.lower, row.upper, multiplier);
  }
  result.stationarity = std::max(input_gradient.lpNorm<Eigen::Infinity>(), slack_gradient.lpNorm<Eigen::Infinity>());
  return result;
}

template<typename Solver> void check_optimal(const control::CondensedQp& problem, const Solver& solver)
{
  const auto quality = optimality(problem, solver);
  CHECK(quality.stationarity < 1e-7);
  CHECK(quality.violation < 2e-6);
  CHECK(quality.complementarity < 1e-6);
}
}// namespace

TEMPLATE_LIST_TEST_CASE("The QP solver returns the known optimum of a small problem", "[qp]", Solvers)
{
  TestType solver;

  const auto result = solver.solve(small_problem(), {});

  REQUIRE(result.status == control::QpStatus::solved);
  CHECK(solver.inputs()[0] == Approx(1.0));
  CHECK(solver.inputs()[1] == Approx(1.0));
  CHECK(result.objective == Approx(-3.0));
}

TEMPLATE_LIST_TEST_CASE("A soft limit of the QP holds exactly while its weight exceeds the price of the limit",
  "[qp]", Solvers)
{
  TestType solver;

  REQUIRE(solver.solve(soft_problem(1.0, 100.0), {}).status == control::QpStatus::solved);

  CHECK(solver.inputs().sum() == Approx(1.0));
  CHECK(solver.slacks()[0] == Approx(0.0).margin(1e-9));
}

TEMPLATE_LIST_TEST_CASE("A soft limit of the QP gives way by its slack when a hard limit needs it", "[qp]", Solvers)
{
  auto problem = soft_problem(1.0, 100.0);
  problem.input_lower = Eigen::Vector2d::Constant(1.0);
  TestType solver;

  REQUIRE(solver.solve(problem, {}).status == control::QpStatus::solved);

  CHECK(solver.inputs().sum() == Approx(2.0));
  CHECK(solver.slacks()[0] == Approx(1.0));
}

TEMPLATE_LIST_TEST_CASE("The solution of random QPs meets the optimality conditions from a cold start", "[qp]", Solvers)
{
  std::mt19937 random{ 7 };
  for (int i = 0; i < 300; ++i) {
    const auto problem = random_problem(random, i % 2 == 0 ? 1.0 : 10.0);
    TestType solver;
    REQUIRE(solver.solve(problem, { .max_iterations = 1000 }).status == control::QpStatus::solved);
    check_optimal(problem, solver);
  }
}

TEMPLATE_LIST_TEST_CASE("The solution of random QPs meets the optimality conditions from the working set of another QP",
  "[qp]", Solvers)
{
  std::mt19937 random{ 8 };
  TestType solver;
  for (int i = 0; i < 300; ++i) {
    const auto problem = random_problem(random, i % 2 == 0 ? 1.0 : 10.0);
    REQUIRE(solver.solve(problem, { .max_iterations = 1000 }).status == control::QpStatus::solved);
    check_optimal(problem, solver);
  }
}

TEMPLATE_LIST_TEST_CASE("The QP solver needs one iteration for the problem that it just solved", "[qp]", Solvers)
{
  std::mt19937 random{ 9 };
  const auto problem = random_problem(random, 10.0);
  TestType solver;
  REQUIRE(solver.solve(problem, { .max_iterations = 1000 }).iterations > 1);

  CHECK(solver.solve(problem, {}).iterations == 1);
  solver.reset();
  CHECK(solver.solve(problem, { .max_iterations = 1000 }).iterations > 1);
}

TEMPLATE_LIST_TEST_CASE("The QP solver stops at the cap on its iterations with a finite point", "[qp]", Solvers)
{
  std::mt19937 random{ 9 };
  const auto problem = random_problem(random, 10.0);
  for (const int cap : { 1, 2, 5 }) {
    TestType solver;

    const auto result = solver.solve(problem, { .max_iterations = cap });

    CHECK(result.status == control::QpStatus::max_iterations);
    CHECK(control::is_usable(result.status));
    CHECK(result.iterations == cap);
    CHECK(solver.inputs().allFinite());
  }
}

TEMPLATE_LIST_TEST_CASE("The QP solver finds the optimum in the solve after one that stopped at the cap",
  "[qp]", Solvers)
{
  std::mt19937 random{ 9 };
  const auto problem = random_problem(random, 10.0);
  TestType solver;
  REQUIRE(solver.solve(problem, { .max_iterations = 3 }).status == control::QpStatus::max_iterations);

  REQUIRE(solver.solve(problem, { .max_iterations = 1000 }).status == control::QpStatus::solved);

  check_optimal(problem, solver);
}

TEMPLATE_LIST_TEST_CASE("The QP solver reports limits that cross as infeasible and unusable", "[qp]", Solvers)
{
  auto crossed_input = small_problem();
  crossed_input.input_lower[0] = 2.0;
  auto crossed_row = small_problem();
  crossed_row.rows.front().lower = 3.0;

  for (const auto& problem : { crossed_input, crossed_row }) {
    TestType solver;
    const auto status = solver.solve(problem, {}).status;
    CHECK(status == control::QpStatus::infeasible);
    CHECK_FALSE(control::is_usable(status));
  }
}

TEMPLATE_LIST_TEST_CASE("The QP solver reports hard limits that exclude each other as infeasible", "[qp]", Solvers)
{
  auto problem = small_problem();
  problem.rows.push_back(problem.rows.front());
  problem.rows.back().lower = 2.5;
  problem.rows.back().upper = control::qp_infinity;
  TestType solver;

  CHECK(solver.solve(problem, {}).status == control::QpStatus::infeasible);
}

TEMPLATE_LIST_TEST_CASE("The QP solver fails a problem with a value that is not a number", "[qp][non_finite]", Solvers)
{
  std::vector<control::CondensedQp> problems(8, soft_problem(1.0, 100.0));
  problems[0].hessian(1, 0) = not_a_number;
  problems[1].gradient[0] = not_a_number;
  problems[2].input_lower[1] = not_a_number;
  problems[3].input_upper[1] = not_a_number;
  problems[4].rows.front().upper = not_a_number;
  problems[5].rows.front().second_coefficient = infinity;
  problems[6].slack_weight = not_a_number;
  problems[7].forms = Eigen::MatrixXd::Constant(2, 1, not_a_number);

  for (const auto& problem : problems) {
    TestType solver;
    CHECK(solver.solve(problem, {}).status == control::QpStatus::failed);
  }
}

TEMPLATE_LIST_TEST_CASE("The QP solver fails a Hessian that is not positive definite", "[qp]", Solvers)
{
  auto problem = small_problem();
  problem.hessian(1, 1) = -1.0;
  TestType solver;

  CHECK(solver.solve(problem, {}).status == control::QpStatus::failed);
}

TEMPLATE_LIST_TEST_CASE("The QP solver solves the next problem after one that failed", "[qp][non_finite]", Solvers)
{
  auto bad = small_problem();
  bad.gradient[0] = not_a_number;
  TestType solver;
  REQUIRE(control::is_usable(solver.solve(small_problem(), {}).status));
  REQUIRE_FALSE(control::is_usable(solver.solve(bad, {}).status));

  REQUIRE(solver.solve(small_problem(), {}).status == control::QpStatus::solved);

  check_optimal(small_problem(), solver);
}

TEMPLATE_LIST_TEST_CASE("The QP solver solves problems whose sizes change", "[qp]", Solvers)
{
  std::mt19937 random{ 10 };
  const auto large = random_problem(random, 10.0);
  auto fewer_rows = large;
  fewer_rows.rows.resize(30);
  TestType solver;

  for (const auto& problem : { large, small_problem(), fewer_rows, soft_problem(1.0, 100.0), large }) {
    REQUIRE(solver.solve(problem, { .max_iterations = 1000 }).status == control::QpStatus::solved);
    check_optimal(problem, solver);
  }
}

TEMPLATE_LIST_TEST_CASE("The QP solver works on after a move", "[qp]", Solvers)
{
  TestType first;
  REQUIRE(first.solve(small_problem(), {}).status == control::QpStatus::solved);

  TestType second{ std::move(first) };

  CHECK(second.inputs()[0] == Approx(1.0));
  REQUIRE(second.solve(small_problem(), {}).status == control::QpStatus::solved);
  check_optimal(small_problem(), second);
}

TEMPLATE_LIST_TEST_CASE("The QP solver allocates no memory after the first solve", "[qp][allocation]", Solvers)
{
  std::mt19937 random{ 11 };
  std::vector<control::CondensedQp> problems;
  for (int i = 0; i < 20; ++i) { problems.push_back(random_problem(random, 10.0)); }
  TestType solver;
  const auto before_first = allocation_count();
  solver.solve(problems.front(), {});
  const auto before = allocation_count();
  REQUIRE(before > before_first);

  for (const auto& problem : problems) { solver.solve(problem, {}); }

  CHECK(allocation_count() == before);
}

TEST_CASE("The point of the QP solver at its cap belongs to its multipliers", "[qp]")
{
  std::mt19937 random{ 9 };
  const auto problem = random_problem(random, 10.0);
  for (const int cap : { 1, 5, 20 }) {
    control::QpSolver solver;
    REQUIRE(solver.solve(problem, { .max_iterations = cap }).status == control::QpStatus::max_iterations);

    const auto quality = optimality(problem, solver);

    CHECK(quality.stationarity < 1e-7);
    CHECK(quality.complementarity < 1e-6);
  }
}
