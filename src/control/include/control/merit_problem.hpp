#pragma once

#include <cstddef>
#include <span>
#include <vector>

#include <Eigen/Dense>
#include <merit/merit.hpp>

#include "control/condensed_qp.hpp"

namespace control {

inline auto as_span(const Eigen::VectorXd& vector) -> std::span<const double>
{
  return { vector.data(), static_cast<std::size_t>(vector.size()) };
}

[[nodiscard]] auto merit_sizes(const CondensedQp& problem) -> merit::Sizes;
[[nodiscard]] auto are_equal(const merit::Sizes& one, const merit::Sizes& other) -> bool;

// Gives a CondensedQp to merit. It allocates memory only when the problem is larger than all before.
class MeritProblem
{
public:
  // The result refers to this object and to `problem`, until the next call.
  auto convert(const CondensedQp& problem) -> merit::Problem;

private:
  Eigen::VectorXd input_lower_;
  Eigen::VectorXd input_upper_;
  std::vector<merit::Row> rows_;
};

}// namespace control
