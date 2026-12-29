#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <limits>
#include <optional>

#include "control/qp_solver.hpp"

using Catch::Approx;

namespace {
constexpr double not_a_number = std::numeric_limits<double>::quiet_NaN();

auto demo_problem() -> control::QpProblem
{
  Eigen::MatrixXd hessian(2, 2);
  hessian << 4.0, 1.0, 1.0, 2.0;
  Eigen::MatrixXd constraints(3, 2);
  constraints << 1.0, 1.0, 1.0, 0.0, 0.0, 1.0;
  return control::QpProblem{ .hessian = hessian.sparseView(),
    .gradient = Eigen::Vector2d{ 1.0, 1.0 },
    .constraints = constraints.sparseView(),
    .lower = Eigen::Vector3d{ 1.0, 0.0, 0.0 },
    .upper = Eigen::Vector3d{ 1.0, 0.7, 0.7 } };
}
}// namespace

TEST_CASE("The QP solver returns the known optimum of the OSQP demo problem", "[qp]")
{
  // Correctness check with accurate settings. The real-time defaults give less accuracy for a bounded solve time.
  const control::QpSettings accurate{
    .max_iterations = 4000, .absolute_tolerance = 1e-6, .relative_tolerance = 1e-6, .polish = true
  };
  const auto result = control::solve_qp(demo_problem(), accurate);

  REQUIRE(result.status == control::QpStatus::solved);
  CHECK(result.solution[0] == Approx(0.3).margin(1e-4));
  CHECK(result.solution[1] == Approx(0.7).margin(1e-4));
  CHECK(result.iterations > 0);
}

TEST_CASE("The real-time default settings solve the demo problem usably with a bounded iteration count", "[qp]")
{
  const control::QpSettings defaults{};
  const auto result = control::solve_qp(demo_problem(), defaults);

  CHECK(control::is_usable(result.status));
  CHECK(result.iterations <= defaults.max_iterations);
  CHECK(result.solution[0] == Approx(0.3).margin(5e-3));
  CHECK(result.solution[1] == Approx(0.7).margin(5e-3));
}

TEST_CASE("The QP solver reports infeasible problems as unusable", "[qp]")
{
  const Eigen::MatrixXd hessian = Eigen::MatrixXd::Identity(1, 1);
  const Eigen::MatrixXd constraints = Eigen::MatrixXd::Ones(2, 1);
  const control::QpProblem problem{ .hessian = hessian.sparseView(),
    .gradient = Eigen::VectorXd::Zero(1),
    .constraints = constraints.sparseView(),
    .lower = Eigen::Vector2d{ 1.0, -5.0 },
    .upper = Eigen::Vector2d{ 2.0, -4.0 } };

  const auto result = control::solve_qp(problem, control::QpSettings{});

  CHECK(result.status == control::QpStatus::infeasible);
  CHECK_FALSE(control::is_usable(result.status));
}

TEST_CASE("The QP solver fails a problem with a value that is not finite", "[qp][non_finite]")
{
  auto bad_gradient = demo_problem();
  bad_gradient.gradient[0] = not_a_number;
  auto bad_bound = demo_problem();
  bad_bound.lower[1] = not_a_number;
  auto bad_hessian = demo_problem();
  bad_hessian.hessian.coeffRef(0, 0) = std::numeric_limits<double>::infinity();
  auto bad_constraint = demo_problem();
  bad_constraint.constraints.coeffRef(0, 0) = not_a_number;

  for (const auto& problem : { bad_gradient, bad_bound, bad_hessian, bad_constraint }) {
    CHECK(control::solve_qp(problem, control::QpSettings{}).status == control::QpStatus::failed);
  }
}

TEST_CASE("The QP solver solves the next problem after one with a value that is not finite", "[qp][non_finite]")
{
  control::QpSolver solver;
  auto bad = demo_problem();
  bad.gradient[0] = not_a_number;
  REQUIRE(control::is_usable(solver.solve(demo_problem(), {}, std::nullopt).status));
  REQUIRE_FALSE(control::is_usable(solver.solve(bad, {}, std::nullopt).status));

  const auto result = solver.solve(demo_problem(), {}, std::nullopt);

  CHECK(result.status == control::QpStatus::solved);
  CHECK(result.solution[0] == Approx(0.3).margin(5e-3));
}

TEST_CASE("The QP solver fails new values that it cannot factorize, and solves the next problem", "[qp]")
{
  control::QpSolver solver;
  auto concave = demo_problem();
  concave.hessian *= -1.0;
  REQUIRE(control::is_usable(solver.solve(demo_problem(), {}, std::nullopt).status));

  CHECK(solver.solve(concave, {}, std::nullopt).status == control::QpStatus::failed);
  CHECK(solver.solve(demo_problem(), {}, std::nullopt).status == control::QpStatus::solved);
}
