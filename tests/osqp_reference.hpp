#pragma once

#include <Eigen/Dense>
#include <Eigen/Sparse>

namespace reference {

// minimize 1/2 x' H x + g' x  subject to  lower <= C x <= upper
struct SparseQp
{
  Eigen::SparseMatrix<double> hessian;
  Eigen::VectorXd gradient;
  Eigen::SparseMatrix<double> constraints;
  Eigen::VectorXd lower;
  Eigen::VectorXd upper;
};

struct SparseSolution
{
  bool solved{};
  Eigen::VectorXd solution;
};

inline constexpr double osqp_infinity = 1e30;

// Solves with a tolerance of 1e-7 and polishes the solution, so that the solution can serve as the reference of another solver.
auto solve_with_osqp(const SparseQp& problem) -> SparseSolution;

}// namespace reference
