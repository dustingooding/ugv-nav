#include "control/qp_check.hpp"

#include <algorithm>
#include <cstddef>
#include <numeric>

namespace control {

auto QpChecker::verify(const CondensedQp& problem, const QpSolution& solution, const QpCheckSettings& tolerances)
  -> merit::Result
{
  if (const auto sizes = merit_sizes(problem); not checker_ or not are_equal(sizes, sizes_)) {
    sizes_ = sizes;
    checker_.emplace(sizes);
  }
  return checker_->verify(problem_.convert(problem),
    { .inputs = as_span(solution.inputs), .slacks = as_span(solution.slacks), .multipliers = as_span(solution.multipliers) },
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
