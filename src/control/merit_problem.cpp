#include "control/merit_problem.hpp"

#include <algorithm>
#include <iterator>

namespace control {

namespace {
  static_assert(qp_infinity == merit::infinite_limit);
  static_assert(QpRow::none == merit::no_index);

  template<typename Derived> auto view_matrix(const Eigen::PlainObjectBase<Derived>& matrix) -> merit::Matrix
  {
    const std::span elements{ matrix.data(), static_cast<std::size_t>(matrix.size()) };
    const merit::Shape shape{ .rows = static_cast<std::size_t>(matrix.rows()),
      .columns = static_cast<std::size_t>(matrix.cols()) };
    return Derived::IsRowMajor ? merit::Matrix::by_rows(elements, shape) : merit::Matrix::by_columns(elements, shape);
  }

  // merit takes no IEEE infinity as a limit. A value that is not a number stays so, and merit rejects it.
  auto within_infinity(double limit) -> double { return std::clamp(limit, -qp_infinity, qp_infinity); }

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

auto merit_sizes(const CondensedQp& problem) -> merit::Sizes
{
  return { .inputs = problem.input_count(),
    .forms = problem.form_count(),
    .slacks = problem.slack_count,
    .rows = problem.row_count() };
}

auto are_equal(const merit::Sizes& one, const merit::Sizes& other) -> bool
{
  return one.inputs == other.inputs and one.forms == other.forms and one.slacks == other.slacks and one.rows == other.rows;
}

auto MeritProblem::convert(const CondensedQp& problem) -> merit::Problem
{
  input_lower_ = problem.input_lower.unaryExpr(&within_infinity);
  input_upper_ = problem.input_upper.unaryExpr(&within_infinity);
  rows_.clear();
  rows_.reserve(problem.rows.size());
  std::ranges::transform(problem.rows, std::back_inserter(rows_), to_merit);

  return { .slack_weight = problem.slack_weight,
    .hessian = view_matrix(problem.hessian),
    .gradient = as_span(problem.gradient),
    .input_lower = as_span(input_lower_),
    .input_upper = as_span(input_upper_),
    .forms = view_matrix(problem.forms).transposed(),// each column of `forms` is a form
    .rows = rows_,
    .curvature_claim = problem.least_curvature };
}

}// namespace control
