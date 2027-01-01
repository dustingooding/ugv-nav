#include <catch2/catch_test_macros.hpp>

#include <array>
#include <limits>

#include "allocation_count.hpp"
#include "control/qp_check.hpp"
#include "control/qp_solver.hpp"

namespace {
constexpr double infinity = std::numeric_limits<double>::infinity();
constexpr control::QpCheckSettings settings{ .enabled = true, .move = 1e-5, .distance = 1e-6 };

// Three inputs, two forms that differ from each other and from their transposed matrix, and one slack:
// - the bound of input 0 is active,
// - the soft row of the first form breaks its limit,
// - the row of input 2 and the second form is active.
auto small_problem() -> control::CondensedQp
{
  return { .hessian = Eigen::Matrix3d{ { 2.0, 0.0, 0.0 }, { 0.5, 1.0, 0.0 }, { 0.0, -0.25, 1.5 } },
    .gradient = Eigen::Vector3d{ -20.0, -20.0, -20.0 },
    .input_lower = Eigen::Vector3d::Constant(-1.5),
    .input_upper = Eigen::Vector3d::Constant(1.5),
    .forms = Eigen::Matrix<double, 3, 2>{ { 1.0, 0.0 }, { 2.0, 0.5 }, { 3.0, -1.0 } },
    .rows = { { .first = 3, .first_coefficient = 1.0, .slack = 0, .slack_coefficient = -1.0, .upper = 1.0 },
      { .first = 2, .first_coefficient = 1.0, .second = 4, .second_coefficient = -2.0, .lower = -6.0, .upper = -3.0 } },
    .slack_count = 1,
    .slack_weight = 2.0,
    .least_curvature = 0.4 };
}

struct Answer
{
  Eigen::VectorXd inputs;
  Eigen::VectorXd slacks;
  Eigen::VectorXd multipliers;

  [[nodiscard]] auto view() const -> control::QpSolution
  {
    return { .inputs = inputs, .slacks = slacks, .multipliers = multipliers };
  }
};

auto answer_of(const control::CondensedQp& problem) -> Answer
{
  control::QpSolver solver;
  REQUIRE(solver.solve(problem, {}).status == control::QpStatus::solved);
  return { .inputs = solver.inputs(), .slacks = solver.slacks(), .multipliers = solver.multipliers() };
}

auto status_of(const control::CondensedQp& problem, const Answer& answer) -> merit::Status
{
  control::QpChecker checker;
  return checker.verify(problem, answer.view(), settings).status;
}
}// namespace

TEST_CASE("The checker accepts the solution of a QP", "[qp_check]")
{
  const auto problem = small_problem();
  const auto answer = answer_of(problem);

  // The problem uses all its parts.
  REQUIRE(answer.multipliers[0] > 0.0);
  REQUIRE(answer.slacks[0] > 0.1);
  REQUIRE(answer.multipliers[4] > 0.0);
  REQUIRE(answer.multipliers[5] != 0.0);
  CHECK(status_of(problem, answer) == merit::Status::accepted);
}

TEST_CASE("The checker does not read the Hessian above its diagonal", "[qp_check]")
{
  auto problem = small_problem();
  const auto answer = answer_of(problem);

  problem.hessian(0, 2) = 100.0;

  CHECK(status_of(problem, answer) == merit::Status::accepted);
}

TEST_CASE("The checker rejects a solution with a changed input", "[qp_check]")
{
  const auto problem = small_problem();
  auto answer = answer_of(problem);

  answer.inputs[1] += 1e-4;

  CHECK(status_of(problem, answer) == merit::Status::out_of_tolerance);
}

TEST_CASE("The checker rejects a solution with a changed slack", "[qp_check]")
{
  const auto problem = small_problem();
  auto answer = answer_of(problem);

  answer.slacks[0] += 1e-4;

  CHECK(status_of(problem, answer) == merit::Status::out_of_tolerance);
}

TEST_CASE("The checker rejects a solution with a changed multiplier", "[qp_check]")
{
  const auto problem = small_problem();
  auto answer = answer_of(problem);

  answer.multipliers[4] *= 1.001;

  CHECK(status_of(problem, answer) == merit::Status::out_of_tolerance);
}

TEST_CASE("The checker rejects a multiplier of a limit that does not exist", "[qp_check]")
{
  const auto problem = small_problem();
  auto answer = answer_of(problem);

  answer.multipliers[4] = -answer.multipliers[4];

  CHECK(status_of(problem, answer) == merit::Status::missing_limit);
}

TEST_CASE("The checker takes a tiny multiplier of a limit that does not exist as zero", "[qp_check]")
{
  auto problem = small_problem();
  problem.input_upper[1] = infinity;
  problem.rows[1].upper = infinity;
  problem.rows[1].lower = -100.0;
  const auto right = answer_of(problem);
  REQUIRE(status_of(problem, right) == merit::Status::accepted);
  const int input = 1;
  const int slack = 3;
  const int row = 5;

  for (const int constraint : { input, slack, row }) {
    REQUIRE(right.multipliers[constraint] == 0.0);
    auto answer = right;
    answer.multipliers[constraint] = 1e-11;
    CHECK(status_of(problem, answer) == merit::Status::accepted);
    answer.multipliers[constraint] = 1e-8;
    CHECK(status_of(problem, answer) == merit::Status::missing_limit);
  }
}

TEST_CASE("The checker takes a tiny multiplier of a limit that is not active as zero", "[qp_check]")
{
  const auto problem = small_problem();
  auto answer = answer_of(problem);
  REQUIRE(answer.multipliers[2] == 0.0);

  // Input 2 is far from its upper limit, so a multiplier that counts moves the limit far.
  answer.multipliers[2] = 1e-11;
  CHECK(status_of(problem, answer) == merit::Status::accepted);
  answer.multipliers[2] = 1e-8;
  CHECK(status_of(problem, answer) == merit::Status::out_of_tolerance);
}

TEST_CASE("The checker refuses a solution with too few multipliers", "[qp_check]")
{
  const auto problem = small_problem();
  auto answer = answer_of(problem);

  answer.multipliers.conservativeResize(answer.multipliers.size() - 1);

  CHECK(status_of(problem, answer) == merit::Status::invalid_call);
}

TEST_CASE("The checker rejects the solution of another problem", "[qp_check]")
{
  auto problem = small_problem();
  const auto answer = answer_of(problem);

  problem.forms(2, 0) += 0.01;

  CHECK(status_of(problem, answer) == merit::Status::out_of_tolerance);
}

TEST_CASE("The checker rejects a solution when the stated curvature is too high", "[qp_check]")
{
  auto problem = small_problem();
  const auto answer = answer_of(problem);

  problem.least_curvature = 1.9;

  CHECK(status_of(problem, answer) == merit::Status::out_of_tolerance);
}

TEST_CASE("The checker takes an infinite bound as no bound", "[qp_check]")
{
  auto problem = small_problem();
  problem.input_lower[1] = -infinity;
  problem.input_upper[1] = infinity;
  problem.rows[1].lower = -infinity;

  CHECK(status_of(problem, answer_of(problem)) == merit::Status::accepted);
}

TEST_CASE("One checker checks problems of different sizes", "[qp_check]")
{
  const auto large = small_problem();
  auto small = small_problem();
  small.rows.pop_back();
  control::QpChecker checker;

  for (const auto& problem : { large, small, large }) {
    CHECK(checker.verify(problem, answer_of(problem).view(), settings).accepted());
  }
}

TEST_CASE("The checker allocates no memory while the sizes stay the same", "[qp_check]")
{
  const auto problem = small_problem();
  const auto answer = answer_of(problem);
  control::QpChecker checker;
  REQUIRE(checker.verify(problem, answer.view(), settings).accepted());

  const auto before = allocation_count();
  const bool accepted = checker.verify(problem, answer.view(), settings).accepted();

  CHECK(allocation_count() == before);
  CHECK(accepted);
}

TEST_CASE("The tally counts the results by the status of the solver and of the checker", "[qp_check]")
{
  const merit::Result accepted{ .status = merit::Status::accepted, .finding = merit::Finding{ .curvature = 1.0 } };
  const merit::Result missing_limit{ .status = merit::Status::missing_limit, .finding = {} };
  control::QpCheckTally tally;

  tally.add(control::QpStatus::solved, accepted);
  tally.add(control::QpStatus::solved, accepted);
  tally.add(control::QpStatus::max_iterations, missing_limit);

  CHECK(tally.count(control::QpStatus::solved, merit::Status::accepted) == 2);
  CHECK(tally.count(control::QpStatus::max_iterations, merit::Status::missing_limit) == 1);
  CHECK(tally.count(control::QpStatus::max_iterations, merit::Status::accepted) == 0);
  CHECK(tally.checked() == 3);
  CHECK(tally.rejected() == 1);
}

TEST_CASE("The tally keeps the largest values of the solutions that the solver calls solved", "[qp_check]")
{
  const auto result = [](double residual_squared, double move) {
    return merit::Result{ .status = merit::Status::out_of_tolerance,
      .finding = merit::Finding{ .residual_squared = residual_squared, .largest_move = move, .curvature = 0.5 } };
  };
  control::QpCheckTally tally;

  tally.add(control::QpStatus::solved, result(4.0, 1.0));
  tally.add(control::QpStatus::solved, result(1.0, 3.0));
  tally.add(control::QpStatus::max_iterations, result(100.0, 100.0));

  CHECK(tally.largest_residual_squared() == 4.0);
  CHECK(tally.largest_move() == 3.0);
  CHECK(tally.largest_distance() == 4.0);
}

TEST_CASE("The tally keeps the longest run of rejected solutions", "[qp_check]")
{
  using enum merit::Status;
  control::QpCheckTally tally;

  for (const auto status : std::array{ accepted, missing_limit, missing_limit, accepted, out_of_tolerance }) {
    tally.add(control::QpStatus::max_iterations, { .status = status, .finding = {} });
  }

  CHECK(tally.longest_rejected_run() == 2);
}
