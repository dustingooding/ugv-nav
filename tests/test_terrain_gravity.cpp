#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>

#include "control/terrain.hpp"
#include "control/vehicle_body.hpp"

using Catch::Approx;

TEST_CASE("Terrain: in-plane gravity is zero on flat ground", "[terrain]")
{
  const control::Terrain flat{};

  CHECK(control::in_plane_gravity(flat, 5.0, 5.0).east == 0.0);
  CHECK(control::in_plane_gravity(flat, 5.0, 5.0).north == 0.0);
}

TEST_CASE("Terrain: in-plane gravity points downhill with magnitude g*sin(theta)", "[terrain]")
{
  const control::Terrain incline{ .grade_east = 0.1 };// rises to the east, so gravity pulls west

  const auto pull = control::in_plane_gravity(incline, 0.0, 0.0);
  const double theta = std::atan(0.1);

  CHECK(pull.east == Approx(-control::standard_gravity * std::sin(theta)));
  CHECK(pull.north == Approx(0.0).margin(1e-12));
}

TEST_CASE("Terrain: in-plane gravity follows the steepest-descent direction", "[terrain]")
{
  const control::Terrain incline{ .grade_east = 0.3, .grade_north = 0.4 };// gradient (0.3, 0.4), |grad| = 0.5

  const auto pull = control::in_plane_gravity(incline, 0.0, 0.0);
  const double magnitude = control::standard_gravity * std::sin(std::atan(0.5));

  CHECK(std::hypot(pull.east, pull.north) == Approx(magnitude));
  CHECK(pull.east == Approx(-magnitude * 0.6));// -grad / |grad| = (-0.6, -0.8)
  CHECK(pull.north == Approx(-magnitude * 0.8));
}
