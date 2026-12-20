#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>

#include "costmap/footprint.hpp"

using Catch::Approx;
using costmap::Footprint;

namespace {
// A body from 1 m behind base_link to 3 m ahead of it, 2 m wide, as for a vehicle with base_link on its rear axle.
const Footprint rear_axle_body{ .outline = { { .x = -1.0, .y = -1.0 },
                                  { .x = 3.0, .y = -1.0 },
                                  { .x = 3.0, .y = 1.0 },
                                  { .x = -1.0, .y = 1.0 } } };
}// namespace

TEST_CASE("Footprint: the inscribed radius reaches the nearest edge from base_link", "[costmap][footprint]")
{
  CHECK(rear_axle_body.inscribed_radius() == Approx(1.0));
}

TEST_CASE("Footprint: the circumscribed radius reaches the farthest corner from base_link", "[costmap][footprint]")
{
  CHECK(rear_axle_body.circumscribed_radius() == Approx(std::hypot(3.0, 1.0)));
}

TEST_CASE("Footprint: base_link outside the outline has no inscribed circle", "[costmap][footprint]")
{
  const Footprint ahead{ .outline = { { .x = 1.0, .y = -1.0 }, { .x = 3.0, .y = -1.0 }, { .x = 3.0, .y = 1.0 },
                           { .x = 1.0, .y = 1.0 } } };
  CHECK(ahead.inscribed_radius() == 0.0);
}

TEST_CASE("Footprint: an empty outline is a point at base_link", "[costmap][footprint]")
{
  const Footprint point;
  CHECK(point.inscribed_radius() == 0.0);
  CHECK(point.circumscribed_radius() == 0.0);
}

TEST_CASE("Footprint: tells whether a point is inside the outline", "[costmap][footprint]")
{
  CHECK(rear_axle_body.contains({ .x = 2.5, .y = 0.5 }));
  CHECK_FALSE(rear_axle_body.contains({ .x = 3.5, .y = 0.5 }));
  CHECK_FALSE(rear_axle_body.contains({ .x = 0.0, .y = -1.5 }));
}
