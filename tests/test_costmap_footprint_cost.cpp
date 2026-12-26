#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <numbers>
#include <vector>

#include "costmap/costmap.hpp"

using Catch::Approx;
using costmap::Costmap;
using costmap::CostmapParams;
using costmap::Estimate;
using costmap::Footprint;
using costmap::GridGeometry;
using costmap::Point;
using costmap::Pose;

namespace {
const GridGeometry twenty_by_twenty{ .origin_x = 0.0, .origin_y = 0.0, .resolution = 0.5, .columns = 40, .rows = 40 };

// From 0.5 m behind base_link to 2 m ahead of it, 1 m wide.
const Footprint long_nose{ .outline = { { .x = -0.5, .y = -0.5 },
                             { .x = 2.0, .y = -0.5 },
                             { .x = 2.0, .y = 0.5 },
                             { .x = -0.5, .y = 0.5 } } };

// Inflation falls off so fast that it adds no cost past the inscribed radius.
const CostmapParams steep_decay{ .unknown_cost = 64.0, .inflation_margin = 0.0, .cost_scaling_factor = 100.0 };

// Free ground with a lethal wall in the column of cells from x = 10 to x = 10.5.
auto wall_at_x_10(double confidence = 1.0) -> Costmap
{
  Costmap costmap{ twenty_by_twenty, steep_decay, long_nose };
  costmap.set_layer("ground", [confidence](Point center) {
    const bool in_wall = center.x > 10.0 and center.x < 10.5;
    return Estimate{ .value = in_wall ? costmap::lethal : 10.0, .confidence = confidence };
  });
  costmap.rebuild();
  return costmap;
}

// Poses due east along y = 10, every 0.25 m from x = 2 to x = 15.
auto due_east() -> std::vector<Pose>
{
  std::vector<Pose> poses;
  for (double x = 2.0; x <= 15.0; x += 0.25) { poses.push_back({ .x = x, .y = 10.0, .yaw = 0.0 }); }
  return poses;
}
}// namespace

TEST_CASE("Footprint cost: a lethal cell under the nose is lethal although base_link is clear", "[costmap][footprint_cost]")
{
  const auto costmap = wall_at_x_10();
  CHECK(costmap.footprint_cost({ .x = 8.75, .y = 10.0, .yaw = 0.0 }).value == Approx(costmap::lethal));
  CHECK(costmap.nav2_value(8.75, 10.0) == 10);
}

TEST_CASE("Footprint cost: the outline turns with the pose", "[costmap][footprint_cost]")
{
  const auto costmap = wall_at_x_10();
  CHECK(costmap.footprint_cost({ .x = 8.75, .y = 10.0, .yaw = std::numbers::pi }).value == Approx(10.0));
}

TEST_CASE("Footprint cost: a footprint narrower than a cell still finds the cell it stands on", "[costmap][footprint_cost]")
{
  Costmap costmap{ twenty_by_twenty, steep_decay, Footprint{} };
  costmap.set_layer("ground", [](Point) { return Estimate{ .value = 30.0, .confidence = 1.0 }; });
  costmap.rebuild();
  CHECK(costmap.footprint_cost({ .x = 5.1, .y = 5.1, .yaw = 0.0 }).value == Approx(30.0));
}

TEST_CASE("Footprint cost: ground off the grid counts as unknown", "[costmap][footprint_cost]")
{
  const auto cost = wall_at_x_10().footprint_cost({ .x = 19.5, .y = 10.0, .yaw = 0.0 });
  CHECK(cost.value == Approx(64.0));
  CHECK(cost.confidence == 0.0);
}

TEST_CASE("Path cost: finds where the footprint first reaches lethal ground", "[costmap][path_cost]")
{
  const auto cost = wall_at_x_10().path_cost(due_east());
  REQUIRE(cost.first_lethal.has_value());
  CHECK(*cost.first_lethal > 5.5);
  CHECK(*cost.first_lethal <= 6.0);
  CHECK(cost.highest == Approx(costmap::lethal));
}

TEST_CASE("Path cost: gives the mean cost along the path", "[costmap][path_cost]")
{
  const auto costmap = wall_at_x_10();
  std::vector<Pose> clear;
  for (double x = 2.0; x <= 6.0; x += 0.25) { clear.push_back({ .x = x, .y = 10.0, .yaw = 0.0 }); }
  const auto cost = costmap.path_cost(clear);
  CHECK_FALSE(cost.first_lethal.has_value());
  CHECK(cost.mean == Approx(10.0));
  CHECK(cost.length == Approx(4.0));
}

TEST_CASE("Called lethal: a wall known with little confidence is called lethal, but costs less than lethal",
  "[costmap][called_lethal]")
{
  const auto costmap = wall_at_x_10(0.6);
  const Pose nose_in_wall{ .x = 8.75, .y = 10.0, .yaw = 0.0 };
  CHECK(costmap.called_lethal(nose_in_wall));
  CHECK(costmap.footprint_cost(nose_in_wall).value < costmap::lethal);
}

TEST_CASE("Called lethal: a pose beside the wall is clear, also within the inflation of a certain wall",
  "[costmap][called_lethal]")
{
  const Pose tail_to_wall{ .x = 9.25, .y = 10.0, .yaw = std::numbers::pi };
  CHECK_FALSE(wall_at_x_10(0.6).called_lethal(tail_to_wall));
  CHECK_FALSE(wall_at_x_10(1.0).called_lethal(tail_to_wall));
}

TEST_CASE("Called lethal: a wall of no confidence is unknown ground, which nobody calls lethal",
  "[costmap][called_lethal]")
{
  CHECK_FALSE(wall_at_x_10(0.0).called_lethal({ .x = 8.75, .y = 10.0, .yaw = 0.0 }));
}

TEST_CASE("Called lethal: a layer of more confidence that gives another cost overrules the call",
  "[costmap][called_lethal]")
{
  auto costmap = wall_at_x_10(0.6);
  costmap.set_layer("seen", [](Point) { return Estimate{ .value = 10.0, .confidence = 0.8 }; });
  costmap.rebuild();
  CHECK_FALSE(costmap.called_lethal({ .x = 8.75, .y = 10.0, .yaw = 0.0 }));
}

TEST_CASE("Called lethal: a cell that stays when the window moves is still called lethal", "[costmap][called_lethal]")
{
  auto costmap = wall_at_x_10(0.6);
  costmap.remove_layer("ground");
  REQUIRE(costmap.recenter({ .x = 12.0, .y = 10.0 }));
  CHECK(costmap.called_lethal({ .x = 8.75, .y = 10.0, .yaw = 0.0 }));
}

TEST_CASE("Called lethal: poses off the grid are not called lethal", "[costmap][called_lethal]")
{
  CHECK_FALSE(wall_at_x_10().called_lethal({ .x = 100.0, .y = 100.0, .yaw = 0.0 }));
}
