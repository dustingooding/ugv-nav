#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>

#include "control/surface_contact.hpp"

using Catch::Approx;

TEST_CASE("The contact frame lies in the surface, forward along the heading and left of it", "[contact]")
{
  const control::Terrain uphill_east{ .grade_east = 0.5 };

  const auto frame = control::contact_frame(uphill_east, 0.0, 0.0, 0.0);

  CHECK(frame.normal.dot(frame.forward) == Approx(0.0).margin(1e-12));
  CHECK(frame.normal.dot(frame.left) == Approx(0.0).margin(1e-12));
  CHECK(frame.forward.z() == Approx(0.5 / std::sqrt(1.25)));// climbing the grade
  CHECK(frame.left.y() == Approx(1.0));
}
