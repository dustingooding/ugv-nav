#pragma once

#include <vector>

#include <Eigen/Dense>

namespace control {

inline constexpr double qp_infinity = 1e30;

// lower <= first_coefficient · e[first] + second_coefficient · e[second] + slack_coefficient · s[slack] <= upper,
// with the expressions e and the slacks s of a CondensedQp. A bound at ±qp_infinity or past it is no bound.
struct QpRow
{
  static constexpr int none = -1;

  int first{};
  double first_coefficient{};
  int second{ none };
  double second_coefficient{};
  int slack{ none };
  double slack_coefficient{};
  double lower{ -qp_infinity };
  double upper{ qp_infinity };
};

// A QP in the inputs u of a horizon and the slacks s of its soft limits:
//   minimize 1/2 u' H u + g' u + slack_weight · Σ (s + 1/2 s²)
//   subject to input_lower <= u <= input_upper, s >= 0, and the rows.
// - The rows share few expressions of u. The expressions e are the inputs, then forms' · u: the index i below the input
//   count is u[i], and the index input_count + j is column j of `forms`. A row joins at most two of them.
// - Thus the solver transforms each expression once, and not each of the many rows.
struct CondensedQp
{
  Eigen::MatrixXd hessian;// only the lower triangle counts
  Eigen::VectorXd gradient;
  Eigen::VectorXd input_lower;
  Eigen::VectorXd input_upper;
  Eigen::MatrixXd forms;// one column for each form
  std::vector<QpRow> rows;
  int slack_count{};
  double slack_weight{ 1.0 };
  // A number that is above zero and below the smallest eigenvalue of the Hessian. Only the check of a solution uses it, and
  // it does not trust it (see QpChecker).
  double least_curvature{};

  [[nodiscard]] auto input_count() const -> int { return static_cast<int>(gradient.size()); }
  [[nodiscard]] auto form_count() const -> int { return static_cast<int>(forms.cols()); }
  [[nodiscard]] auto row_count() const -> int { return static_cast<int>(rows.size()); }
  [[nodiscard]] auto variable_count() const -> int { return input_count() + slack_count; }
};

}// namespace control
