#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "osqp_reference.hpp"

using Catch::Approx;

TEST_CASE("The OSQP reference returns the known optimum of the OSQP demo problem", "[qp][reference]")
{
  Eigen::MatrixXd hessian(2, 2);
  hessian << 4.0, 1.0, 1.0, 2.0;
  Eigen::MatrixXd constraints(3, 2);
  constraints << 1.0, 1.0, 1.0, 0.0, 0.0, 1.0;

  const auto result = reference::solve_with_osqp({ .hessian = hessian.sparseView(),
    .gradient = Eigen::Vector2d{ 1.0, 1.0 },
    .constraints = constraints.sparseView(),
    .lower = Eigen::Vector3d{ 1.0, 0.0, 0.0 },
    .upper = Eigen::Vector3d{ 1.0, 0.7, 0.7 } });

  REQUIRE(result.solved);
  CHECK(result.solution[0] == Approx(0.3).margin(1e-7));
  CHECK(result.solution[1] == Approx(0.7).margin(1e-7));
}
