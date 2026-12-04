#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <numbers>
#include <vector>

#include "control/angles.hpp"
#include "control/dubins.hpp"

using Catch::Approx;

namespace {
constexpr double radius = 4.0;

const std::vector<std::pair<control::Pose, control::Pose>> journeys{
  { { 0, 0, 0 }, { 20, 5, 0.5 } },
  { { 0, 0, 0 }, { -6, 3, std::numbers::pi } },// a goal behind, facing back
  { { 0, 0, 0.6 }, { -6.7, 1.1, std::numbers::pi / 2 } },// facing away from a path beside it
  { { 3, -2, -1.0 }, { 3, 2, 1.0 } },
  { { 0, 0, 0 }, { 1, 0, 0 } },
};
}// namespace

TEST_CASE("A Dubins path straight ahead to a goal on the same heading is a straight line", "[dubins]")
{
  const auto path = control::shortest_dubins_path({ 0, 0, 0 }, { 25, 0, 0 }, radius);

  CHECK(path.length() == Approx(25.0));
  CHECK(path.sample(12.0).curvature == Approx(0.0).margin(1e-9));
}

TEST_CASE("A Dubins path turns a vehicle around onto the parallel lane in one half circle", "[dubins]")
{
  const auto path = control::shortest_dubins_path({ 0, 0, 0 }, { 0, 2 * radius, std::numbers::pi }, radius);

  CHECK(path.length() == Approx(std::numbers::pi * radius));
}

TEST_CASE("A Dubins path ends at the goal, facing the goal's heading", "[dubins]")
{
  for (const auto& [start, goal] : journeys) {
    const auto path = control::shortest_dubins_path(start, goal, radius);
    const auto end = path.sample(path.length());

    CHECK(end.x == Approx(goal.x).margin(1e-6));
    CHECK(end.y == Approx(goal.y).margin(1e-6));
    CHECK(control::wrap_angle(end.yaw - goal.yaw) == Approx(0.0).margin(1e-6));
  }
}

TEST_CASE("A Dubins path starts at the vehicle, facing its heading", "[dubins]")
{
  for (const auto& [start, goal] : journeys) {
    const auto begin = control::shortest_dubins_path(start, goal, radius).sample(0.0);

    CHECK(begin.x == Approx(start.x).margin(1e-9));
    CHECK(begin.y == Approx(start.y).margin(1e-9));
    CHECK(control::wrap_angle(begin.yaw - start.yaw) == Approx(0.0).margin(1e-9));
  }
}

TEST_CASE("A Dubins path never turns tighter than its turning radius", "[dubins]")
{
  for (const auto& [start, goal] : journeys) {
    const auto path = control::shortest_dubins_path(start, goal, radius);
    for (double distance = 0.0; distance <= path.length(); distance += 0.1) {
      CHECK(std::abs(path.sample(distance).curvature) <= Approx(1.0 / radius));
    }
  }
}
