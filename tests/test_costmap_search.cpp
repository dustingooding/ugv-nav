#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <vector>

#include "costmap/search.hpp"

using Catch::Approx;

namespace {
// A 2 m square vehicle on 0.5 m cells over x from -10 to 40 m and y from -20 to 20 m.
auto map_with(costmap::CostLayer layer) -> costmap::Costmap
{
  costmap::Costmap map{ costmap::GridGeometry::covering({ .x = -10.0, .y = -20.0 }, { .x = 40.0, .y = 20.0 }, 0.5),
    costmap::CostmapParams{},
    costmap::Footprint{ .outline = { { -1.0, -1.0 }, { 1.0, -1.0 }, { 1.0, 1.0 }, { -1.0, 1.0 } } } };
  map.set_layer("ground", std::move(layer));
  map.rebuild();
  return map;
}

auto free_ground(costmap::Point) -> costmap::Estimate { return { .value = 0.0, .confidence = 1.0 }; }

// A lethal wall across x = 15 m, with a gap from y = 6 to 12 m.
auto wall_with_gap(costmap::Point center) -> costmap::Estimate
{
  const bool in_wall = std::abs(center.x - 15.0) < 0.5 and (center.y < 6.0 or center.y > 12.0);
  return { .value = in_wall ? costmap::lethal : 0.0, .confidence = 1.0 };
}

// A lethal wall across x = 15 m over the whole map.
auto closed_wall(costmap::Point center) -> costmap::Estimate
{
  return { .value = std::abs(center.x - 15.0) < 0.5 ? costmap::lethal : 0.0, .confidence = 1.0 };
}

// Expensive ground (200) from x = 10 to 20 m and y = -4 to 4 m, on free ground.
auto expensive_patch(costmap::Point center) -> costmap::Estimate
{
  const bool in_patch = center.x > 10.0 and center.x < 20.0 and std::abs(center.y) < 4.0;
  return { .value = in_patch ? 200.0 : 0.0, .confidence = 1.0 };
}

auto length_of(const std::vector<costmap::Pose>& poses) -> double
{
  double length = 0.0;
  for (std::size_t i = 1; i < poses.size(); ++i) {
    length += std::hypot(poses[i].x - poses[i - 1].x, poses[i].y - poses[i - 1].y);
  }
  return length;
}

auto wrapped(double angle) -> double { return std::remainder(angle, 2.0 * std::numbers::pi); }

const costmap::Pose east_at_origin{ .x = 0.0, .y = 0.0, .yaw = 0.0 };
}// namespace

TEST_CASE("Search on free ground goes about straight to the goal and ends on it", "[costmap][search]")
{
  const auto map = map_with(free_ground);

  const auto path = costmap::search_path(map, east_at_origin, { .x = 30.0, .y = 0.0 }, { .turning_radius = 6.0 });

  REQUIRE(path.has_value());
  CHECK(length_of(*path) == Approx(30.0).margin(1.0));
  CHECK(path->back().x == Approx(30.0));
  CHECK(path->back().y == Approx(0.0).margin(1e-9));
  CHECK(path->front().x == Approx(0.0).margin(1e-9));
}

TEST_CASE("Search goes through the gap in a lethal wall and keeps the footprint off lethal ground", "[costmap][search]")
{
  const auto map = map_with(wall_with_gap);

  const auto path = costmap::search_path(map, east_at_origin, { .x = 30.0, .y = 0.0 }, { .turning_radius = 6.0 });

  REQUIRE(path.has_value());
  const auto at_wall = std::ranges::min_element(*path, {}, [](const auto& pose) { return std::abs(pose.x - 15.0); });
  CHECK(at_wall->y > 6.0);
  CHECK(at_wall->y < 12.0);
  CHECK_FALSE(map.path_cost(*path).first_lethal.has_value());
}

TEST_CASE("Search finds no path through a closed lethal wall", "[costmap][search]")
{
  const auto map = map_with(closed_wall);

  const auto path = costmap::search_path(map, east_at_origin, { .x = 30.0, .y = 0.0 }, { .turning_radius = 6.0 });

  CHECK_FALSE(path.has_value());
}

TEST_CASE("Search finds no path to a goal on lethal ground", "[costmap][search]")
{
  const auto map = map_with(closed_wall);

  const auto path = costmap::search_path(map, east_at_origin, { .x = 15.0, .y = 0.0 }, { .turning_radius = 6.0 });

  CHECK_FALSE(path.has_value());
}

TEST_CASE("Search turns no tighter than the turning radius", "[costmap][search]")
{
  const auto map = map_with(free_ground);
  constexpr double radius = 6.0;

  const auto path = costmap::search_path(map, east_at_origin, { .x = -5.0, .y = 0.0 }, { .turning_radius = radius });

  REQUIRE(path.has_value());
  for (std::size_t i = 2; i + 1 < path->size(); ++i) {
    const auto& before = (*path)[i - 1];
    const auto& pose = (*path)[i];
    const double step = std::hypot(pose.x - before.x, pose.y - before.y);
    // A chord of an arc is a little shorter than the arc.
    CHECK(std::abs(wrapped(pose.yaw - before.yaw)) <= 1.01 * step / radius + 1e-6);
  }
  CHECK(length_of(*path) > 2.0 * radius);
}

TEST_CASE("Search for a vehicle that pivots turns in place toward a goal behind it", "[costmap][search]")
{
  const auto map = map_with(free_ground);

  const auto path = costmap::search_path(map, east_at_origin, { .x = -8.0, .y = 0.0 }, { .turning_radius = 0.0 });

  REQUIRE(path.has_value());
  CHECK(length_of(*path) == Approx(8.0).margin(1.0));
}

TEST_CASE("Search goes around expensive ground when the detour costs less", "[costmap][search]")
{
  const auto map = map_with(expensive_patch);

  const auto path = costmap::search_path(
    map, east_at_origin, { .x = 30.0, .y = 0.0 }, { .turning_radius = 6.0, .cost_penalty = 4.0 });

  REQUIRE(path.has_value());
  const auto widest = std::ranges::max_element(*path, {}, [](const auto& pose) { return std::abs(pose.y); });
  CHECK(std::abs(widest->y) > 4.0);
}

TEST_CASE("Search with no cost penalty crosses expensive ground on the shortest path", "[costmap][search]")
{
  const auto map = map_with(expensive_patch);

  const auto path = costmap::search_path(
    map, east_at_origin, { .x = 30.0, .y = 0.0 }, { .turning_radius = 6.0, .cost_penalty = 0.0 });

  REQUIRE(path.has_value());
  CHECK(length_of(*path) == Approx(30.0).margin(1.0));
}

TEST_CASE("Search with a goal heading arrives at the goal on that heading", "[costmap][search]")
{
  const auto map = map_with(free_ground);
  constexpr double radius = 6.0;
  const costmap::Pose goal{ .x = 20.0, .y = 10.0, .yaw = 0.5 * std::numbers::pi };

  const auto path = costmap::search_path_to_pose(map, east_at_origin, goal, { .turning_radius = radius });

  REQUIRE(path.has_value());
  CHECK(path->back().x == Approx(20.0).margin(1e-6));
  CHECK(path->back().y == Approx(10.0).margin(1e-6));
  CHECK(std::abs(wrapped(path->back().yaw - goal.yaw)) < 0.1);
  const auto& before = (*path)[path->size() - 2];
  CHECK(std::abs(wrapped(std::atan2(goal.y - before.y, goal.x - before.x) - goal.yaw)) < 0.2);
}

TEST_CASE("Search with a goal heading for a vehicle that pivots ends on that heading", "[costmap][search]")
{
  const auto map = map_with(free_ground);
  const costmap::Pose goal{ .x = 10.0, .y = 0.0, .yaw = std::numbers::pi };

  const auto path = costmap::search_path_to_pose(map, east_at_origin, goal, { .turning_radius = 0.0 });

  REQUIRE(path.has_value());
  CHECK(std::abs(wrapped(path->back().yaw - goal.yaw)) < 0.1);
  CHECK(path->back().x == Approx(10.0).margin(1e-6));
}

TEST_CASE("Search starts from a pose whose footprint is near lethal ground and moves away from it", "[costmap][search]")
{
  const auto map = map_with(closed_wall);
  // The nose 0.9 m from the wall: the footprint covers cells of the inscribed cost, and the vehicle can pivot there.
  const costmap::Pose near_the_wall{ .x = 12.6, .y = 0.0, .yaw = 0.0 };
  REQUIRE(map.footprint_cost(near_the_wall).value >= costmap::inscribed);

  const auto path = costmap::search_path(map, near_the_wall, { .x = 0.0, .y = 0.0 }, { .turning_radius = 0.0 });

  REQUIRE(path.has_value());
  CHECK_FALSE(map.path_cost(*path).first_lethal.has_value());
}

TEST_CASE("Search takes a way around poses that the vehicle does not hold on their heading", "[costmap][search]")
{
  const auto map = map_with(free_ground);
  // A bank from x = 10 to 12 m and y = -8 to 8 m that the vehicle holds only when it heads north or south.
  const auto on_bank = [](const costmap::Pose& pose) {
    return pose.x > 10.0 and pose.x < 12.0 and std::abs(pose.y) < 8.0;
  };
  const auto holds = [&](const costmap::Pose& pose) { return not on_bank(pose) or std::abs(std::sin(pose.yaw)) > 0.9; };

  const auto path = costmap::search_path(
    map, east_at_origin, { .x = 20.0, .y = 0.0 }, { .turning_radius = 3.0, .cost_penalty = 2.0, .holds = holds });

  REQUIRE(path.has_value());
  CHECK(std::ranges::any_of(*path, [](const auto& pose) { return std::abs(pose.y) > 7.0; }));
}

TEST_CASE("Search finds no path to a goal heading that the vehicle does not hold", "[costmap][search]")
{
  const auto map = map_with(free_ground);
  const auto holds = [](const costmap::Pose& pose) { return pose.x < 8.0 or std::abs(std::sin(pose.yaw)) < 0.5; };
  const costmap::Pose goal{ .x = 10.0, .y = 0.0, .yaw = std::numbers::pi / 2.0 };

  CHECK_FALSE(costmap::search_path_to_pose(
    map, east_at_origin, goal, { .turning_radius = 0.0, .cost_penalty = 2.0, .holds = holds }));
}

namespace {
// A map with the inscribed cost as a floor where `inside`: ground that a path may leave but not enter.
template<typename Inside> auto map_with_exit_only(costmap::CostLayer layer, Inside inside) -> costmap::Costmap
{
  auto map = map_with(std::move(layer));
  map.set_floor(
    "zones", [=](costmap::Point center) { return inside(center) ? costmap::inscribed : costmap::free_space; });
  map.rebuild();
  return map;
}
}// namespace

TEST_CASE("Search leaves ground of the inscribed cost that the vehicle starts deep inside", "[costmap][search]")
{
  const auto map = map_with_exit_only(free_ground, [](costmap::Point center) { return center.x < 8.0; });

  const auto path = costmap::search_path(map, east_at_origin, { .x = 30.0, .y = 0.0 }, { .turning_radius = 6.0 });

  REQUIRE(path.has_value());
  CHECK(path->back().x == Approx(30.0));
}

TEST_CASE("Search that left ground of the inscribed cost does not enter it again", "[costmap][search]")
{
  // The start zone, and a wall of the same cost across x = 15 m with a gap from y = 6 to 12 m.
  const auto map = map_with_exit_only(free_ground, [](costmap::Point center) {
    return center.x < 4.0 or (std::abs(center.x - 15.0) < 0.5 and (center.y < 6.0 or center.y > 12.0));
  });

  const auto path = costmap::search_path(map, east_at_origin, { .x = 30.0, .y = 0.0 }, { .turning_radius = 3.0 });

  REQUIRE(path.has_value());
  const auto at_wall = std::ranges::min_element(*path, {}, [](const auto& pose) { return std::abs(pose.x - 15.0); });
  CHECK(at_wall->y > 6.0);
  CHECK(at_wall->y < 12.0);
}

TEST_CASE("Search does not leave ground of the inscribed cost over lethal ground", "[costmap][search]")
{
  const auto map = map_with_exit_only(closed_wall, [](costmap::Point center) { return center.x < 20.0; });

  CHECK_FALSE(costmap::search_path(map, east_at_origin, { .x = 30.0, .y = 0.0 }, { .turning_radius = 6.0 }));
}

TEST_CASE("Search keeps off the poses that are forbidden, also when it leaves ground of the inscribed cost",
  "[costmap][search]")
{
  const auto map = map_with_exit_only(free_ground, [](costmap::Point center) { return center.x < 20.0; });
  const auto forbids = [](const costmap::Pose& pose) { return std::abs(pose.x - 10.0) < 2.0 and std::abs(pose.y) < 5.0; };

  const auto path = costmap::search_path(map, east_at_origin, { .x = 30.0, .y = 0.0 },
    { .turning_radius = 3.0, .cost_penalty = 2.0, .holds = {}, .forbids = forbids });

  REQUIRE(path.has_value());
  CHECK(std::ranges::any_of(*path, [](const auto& pose) { return std::abs(pose.y) >= 4.5; }));
}

TEST_CASE("Search proves that no way exists from the goal side, with few poses checked", "[costmap][search]")
{
  // A band across the whole map that the vehicle holds on no heading. The costs do not show it.
  const auto map = map_with(free_ground);
  std::size_t checked = 0;
  const auto holds = [&](const costmap::Pose& pose) {
    ++checked;
    return pose.x < 30.0 or pose.x > 33.0;
  };

  CHECK_FALSE(costmap::search_path(map, east_at_origin, { .x = 36.0, .y = 0.0 },
    { .turning_radius = 3.0, .holds = holds, .proof_after = 100 }));

  const std::size_t cells = map.geometry().cell_count();
  CHECK(checked < 2 * cells);
}

TEST_CASE("The proof that no way exists does not stop a search that has a way", "[costmap][search]")
{
  const auto map = map_with(wall_with_gap);
  const costmap::SearchParams at_once{ .turning_radius = 3.0, .proof_after = 0 };
  const costmap::SearchParams never{ .turning_radius = 3.0, .proof_after = 2'000'000 };

  const auto checked = costmap::search_path(map, east_at_origin, { .x = 30.0, .y = 0.0 }, at_once);
  const auto unchecked = costmap::search_path(map, east_at_origin, { .x = 30.0, .y = 0.0 }, never);

  REQUIRE(checked.has_value());
  REQUIRE(unchecked.has_value());
  CHECK(checked->size() == unchecked->size());
}

TEST_CASE("The proof that no way exists knows that a path may leave ground of the inscribed cost", "[costmap][search]")
{
  const auto map = map_with_exit_only(free_ground, [](costmap::Point center) { return center.x < 20.0; });

  CHECK(costmap::search_path(
    map, east_at_origin, { .x = 30.0, .y = 0.0 }, { .turning_radius = 6.0, .proof_after = 0 }));
}

TEST_CASE("The proof that no way exists knows that a path may leave a pose that does not hold", "[costmap][search]")
{
  const auto map = map_with(free_ground);
  const auto holds = [](const costmap::Pose& pose) { return pose.x > 6.0; };

  CHECK(costmap::search_path(
    map, east_at_origin, { .x = 30.0, .y = 0.0 }, { .turning_radius = 3.0, .holds = holds, .proof_after = 0 }));
}

TEST_CASE("Search ends early when no pose leads into the goal at the turning radius", "[costmap][search]")
{
  const auto map = map_with(free_ground);
  std::size_t checked = 0;
  // In a block of 6 m around the goal, the vehicle holds only the middle row, and only when it heads north or south. So
  // the cells lead to the goal, but the vehicle cannot turn onto a heading that it holds there.
  const auto holds = [&](const costmap::Pose& pose) {
    ++checked;
    const bool in_block = std::abs(pose.x - 20.0) < 3.0 and std::abs(pose.y) < 3.0;
    return not in_block or (std::abs(pose.y) < 0.5 and std::abs(std::sin(pose.yaw)) > 0.9);
  };

  CHECK_FALSE(costmap::search_path(
    map, east_at_origin, { .x = 20.0, .y = 0.0 }, { .turning_radius = 6.0, .holds = holds, .proof_after = 1'000 }));

  // A search to its end checks about all headings of all cells.
  CHECK(checked < 5 * map.geometry().cell_count());
}

TEST_CASE("Search counts a goal as open when more poses lead into it than its settings say", "[costmap][search]")
{
  const auto map = map_with(free_ground);
  const auto poses_checked = [&](std::size_t open_goal_poses) {
    std::size_t checked = 0;
    // As above: the vehicle cannot turn onto a heading that it holds at the goal.
    const auto holds = [&](const costmap::Pose& pose) {
      ++checked;
      const bool in_block = std::abs(pose.x - 20.0) < 3.0 and std::abs(pose.y) < 3.0;
      return not in_block or (std::abs(pose.y) < 0.5 and std::abs(std::sin(pose.yaw)) > 0.9);
    };
    const costmap::SearchParams search{
      .turning_radius = 6.0, .holds = holds, .proof_after = 1'000, .open_goal_poses = open_goal_poses
    };
    CHECK_FALSE(costmap::search_path(map, east_at_origin, { .x = 20.0, .y = 0.0 }, search));
    return checked;
  };

  CHECK(poses_checked(0) > 5 * poses_checked(5'000));
}

TEST_CASE("Search does not end early when a pose near the start leads into the goal", "[costmap][search]")
{
  const auto map = map_with(free_ground);
  // Only a narrow lane along y = 0 leads east onto the goal.
  const auto holds = [](const costmap::Pose& pose) {
    return std::abs(pose.x - 20.0) > 4.0 or std::abs(pose.y) > 4.0
           or (std::abs(pose.y) < 0.75 and std::abs(std::remainder(pose.yaw, 2.0 * std::numbers::pi)) < 0.3);
  };

  CHECK(costmap::search_path(
    map, east_at_origin, { .x = 20.0, .y = 0.0 }, { .turning_radius = 6.0, .holds = holds, .proof_after = 0 }));
}
