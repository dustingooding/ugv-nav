#include "control/qp_check.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <iterator>
#include <numeric>
#include <span>

namespace control {

namespace {
  static_assert(qp_infinity == merit::infinite_limit);
  static_assert(QpRow::none == merit::no_index);

  auto view(const Eigen::VectorXd& vector) -> std::span<const double>
  {
    return { vector.data(), static_cast<std::size_t>(vector.size()) };
  }

  template<typename Derived> auto view(const Eigen::PlainObjectBase<Derived>& matrix) -> merit::Matrix
  {
    const std::span elements{ matrix.data(), static_cast<std::size_t>(matrix.size()) };
    const merit::Shape shape{ .rows = static_cast<std::size_t>(matrix.rows()),
      .columns = static_cast<std::size_t>(matrix.cols()) };
    return Derived::IsRowMajor ? merit::Matrix::by_rows(elements, shape) : merit::Matrix::by_columns(elements, shape);
  }

  // merit takes no IEEE infinity as a limit. A value that is not a number stays so, and merit rejects it.
  auto within_infinity(double limit) -> double { return std::clamp(limit, -qp_infinity, qp_infinity); }

  // The multiplier of a limit pair, or zero for one that is near zero and belongs to a limit that does not exist.
  auto without_rounding(double multiplier, double lower, double upper) -> double
  {
    constexpr double near_zero = 1e-9;// far above the tolerance of DAQP. The largest multipliers are about 1000.
    const bool has_no_limit = multiplier > 0.0 ? upper >= qp_infinity : lower <= -qp_infinity;
    return has_no_limit and std::abs(multiplier) < near_zero ? 0.0 : multiplier;
  }

  auto to_merit(const QpRow& row) -> merit::Row
  {
    return { .first = row.first,
      .first_coefficient = row.first_coefficient,
      .second = row.second,
      .second_coefficient = row.second_coefficient,
      .slack = row.slack,
      .slack_coefficient = row.slack_coefficient,
      .lower = within_infinity(row.lower),
      .upper = within_infinity(row.upper) };
  }
}// namespace

auto QpChecker::fits(const CondensedQp& problem) const -> bool
{
  return checker_ and sizes_.inputs == problem.input_count() and sizes_.forms == problem.form_count()
         and sizes_.slacks == problem.slack_count and sizes_.rows == problem.row_count();
}

void QpChecker::resize(const CondensedQp& problem)
{
  sizes_ = { .inputs = problem.input_count(),
    .forms = problem.form_count(),
    .slacks = problem.slack_count,
    .rows = problem.row_count() };
  checker_.emplace(sizes_);
  rows_.reserve(problem.rows.size());
}

void QpChecker::copy_multipliers(const CondensedQp& problem, const Eigen::VectorXd& multipliers)
{
  multipliers_ = multipliers;
  // merit refuses multipliers of a wrong count.
  if (multipliers_.size() != problem.variable_count() + problem.row_count()) { return; }
  const auto clean = [&](int constraint, double lower, double upper) {
    multipliers_[constraint] = without_rounding(multipliers_[constraint], lower, upper);
  };
  for (int i = 0; i < problem.input_count(); ++i) { clean(i, problem.input_lower[i], problem.input_upper[i]); }
  for (int i = problem.input_count(); i < problem.variable_count(); ++i) { clean(i, 0.0, qp_infinity); }
  for (int r = 0; r < problem.row_count(); ++r) {
    const auto& row = problem.rows[static_cast<std::size_t>(r)];
    clean(problem.variable_count() + r, row.lower, row.upper);
  }
}

auto QpChecker::verify(const CondensedQp& problem, const QpSolution& solution, const QpCheckSettings& tolerances)
  -> merit::Result
{
  if (not fits(problem)) { resize(problem); }
  input_lower_ = problem.input_lower.unaryExpr(&within_infinity);
  input_upper_ = problem.input_upper.unaryExpr(&within_infinity);
  rows_.clear();
  std::ranges::transform(problem.rows, std::back_inserter(rows_), to_merit);
  copy_multipliers(problem, solution.multipliers);

  return checker_->verify({ .slack_weight = problem.slack_weight,
                            .hessian = view(problem.hessian),
                            .gradient = view(problem.gradient),
                            .input_lower = view(input_lower_),
                            .input_upper = view(input_upper_),
                            .forms = view(problem.forms).transposed(),// each column of `forms` is a form
                            .rows = rows_,
                            .curvature_claim = problem.least_curvature },
    { .inputs = view(solution.inputs), .slacks = view(solution.slacks), .multipliers = view(multipliers_) },
    { .move = tolerances.move, .distance = tolerances.distance });
}

void QpCheckTally::add(QpStatus solver, const merit::Result& result)
{
  ++counts_.at(static_cast<std::size_t>(solver)).at(static_cast<std::size_t>(result.status));
  rejected_run_ = result.accepted() ? 0 : rejected_run_ + 1;
  longest_rejected_run_ = std::max(longest_rejected_run_, rejected_run_);
  if (solver != QpStatus::solved or not result.finding) { return; }
  largest_residual_squared_ = std::max(largest_residual_squared_, result.finding->residual_squared);
  largest_move_ = std::max(largest_move_, result.finding->largest_move);
  largest_distance_ = std::max(largest_distance_, result.finding->distance());
}

auto QpCheckTally::count(QpStatus solver, merit::Status check) const -> long
{
  return counts_.at(static_cast<std::size_t>(solver)).at(static_cast<std::size_t>(check));
}

auto QpCheckTally::checked() const -> long
{
  return std::accumulate(counts_.begin(), counts_.end(), 0L, [](long sum, const auto& row) {
    return std::accumulate(row.begin(), row.end(), sum);
  });
}

auto QpCheckTally::rejected() const -> long
{
  const auto accepted = std::accumulate(counts_.begin(), counts_.end(), 0L, [](long sum, const auto& row) {
    return sum + row[static_cast<std::size_t>(merit::Status::accepted)];
  });
  return checked() - accepted;
}

auto to_string(merit::Status status) -> const char*
{
  switch (status) {
  case merit::Status::invalid_call:
    return "invalid_call";
  case merit::Status::accepted:
    return "accepted";
  case merit::Status::out_of_tolerance:
    return "out_of_tolerance";
  case merit::Status::invalid_data:
    return "invalid_data";
  case merit::Status::missing_limit:
    return "missing_limit";
  case merit::Status::too_large:
    return "too_large";
  }
  return "unknown";
}

}// namespace control
