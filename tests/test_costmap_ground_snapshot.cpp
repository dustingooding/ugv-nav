#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <memory>

#include "costmap/ground_snapshot.hpp"

using Catch::Approx;
using costmap::Estimate;
using costmap::GroundSample;

namespace {
auto grip_source(double value, double confidence) -> costmap::GroundSource
{
  return [=](double x, double) {
    return x < 0.0 ? GroundSample{} : GroundSample{ .grip = Estimate{ .value = value, .confidence = confidence } };
  };
}

// The map states grip 0.8, this drive learned 0.1.
auto ground_of_this_drive() -> costmap::GroundMap
{
  costmap::GroundMap ground;
  ground.set_source("surface", grip_source(0.8, 0.6));
  ground.set_source("learned", grip_source(0.1, 0.9), costmap::GroundSourceKind::learned);
  return ground;
}

const auto area = costmap::GridGeometry::around({}, 10.0, 0.5);
}// namespace

TEST_CASE("Ground snapshot: it holds the stated ground, and nothing that the vehicle learned on this drive",
  "[costmap][ground_snapshot]")
{
  const auto snapshot = std::make_shared<const costmap::GroundSnapshot>(costmap::snapshot_of(ground_of_this_drive(), {}, area));

  const auto prior = costmap::prior_source(snapshot)(2.0, 1.0);

  REQUIRE(prior.grip.has_value());
  CHECK(prior.grip->value == Approx(0.8));
  CHECK(prior.grip->confidence == Approx(0.6));
  CHECK_FALSE(costmap::earlier_drives_source(snapshot)(2.0, 1.0).grip.has_value());
}

TEST_CASE("Ground snapshot: it knows nothing where no source does, and nothing outside its area",
  "[costmap][ground_snapshot]")
{
  const auto snapshot = std::make_shared<const costmap::GroundSnapshot>(costmap::snapshot_of(ground_of_this_drive(), {}, area));
  const auto prior = costmap::prior_source(snapshot);

  CHECK_FALSE(prior(-2.0, 1.0).grip.has_value());
  CHECK_FALSE(prior(2.0, 1.0).drag.has_value());
  CHECK_FALSE(prior(20.0, 1.0).grip.has_value());
}

TEST_CASE("Ground snapshot: what the vehicle learned on earlier drives is apart from the stated ground",
  "[costmap][ground_snapshot]")
{
  const auto snapshot = std::make_shared<const costmap::GroundSnapshot>(
    costmap::snapshot_of(ground_of_this_drive(), grip_source(0.3, 0.7), area));

  const auto earlier = costmap::earlier_drives_source(snapshot)(2.0, 1.0);

  REQUIRE(earlier.grip.has_value());
  CHECK(earlier.grip->value == Approx(0.3));
  CHECK(costmap::prior_source(snapshot)(2.0, 1.0).grip->value == Approx(0.8));
}
