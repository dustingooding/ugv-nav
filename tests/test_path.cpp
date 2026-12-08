#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <vector>

#include "control/path.hpp"

using Catch::Approx;

namespace {
auto straight_path() -> control::Path
{
  const std::vector<control::Waypoint> waypoints{ { 0.0, 0.0 }, { 10.0, 0.0 } };
  return control::Path::through_waypoints(waypoints, control::PathClosure::open);
}

const std::vector<control::Waypoint> l_turn{ { 0, 0 }, { 10, 0 }, { 20, 0 }, { 20, 10 }, { 20, 20 } };

constexpr double circle_radius = 15.0;

auto circle_path() -> control::Path
{
  std::vector<control::Waypoint> points;
  const int count = 12;
  for (int i = 0; i < count; ++i) {
    const double angle = 2.0 * std::numbers::pi * i / count;
    points.push_back({ .x = circle_radius * std::cos(angle), .y = circle_radius * std::sin(angle) });
  }
  return control::Path::through_waypoints(points, control::PathClosure::closed);
}
}// namespace

TEST_CASE("Two waypoints produce the straight segment between them", "[path]")
{
  const auto path = straight_path();
  const auto middle = path.sample(5.0);

  CHECK(path.length() == Approx(10.0).margin(1e-6));
  CHECK(middle.x == Approx(5.0));
  CHECK(middle.y == Approx(0.0).margin(1e-9));
  CHECK(middle.yaw == Approx(0.0).margin(1e-9));
  CHECK(middle.curvature == Approx(0.0).margin(1e-6));
}

TEST_CASE("Sampling an open path beyond its ends clamps to the endpoints", "[path]")
{
  const auto path = straight_path();

  CHECK(path.sample(-3.0).x == Approx(0.0).margin(1e-9));
  CHECK(path.sample(25.0).x == Approx(10.0));
}

TEST_CASE("Projection finds the closest arc length", "[path]")
{
  CHECK(straight_path().project(3.2, 1.5) == Approx(3.2).margin(1e-6));
}

TEST_CASE("The path passes through every waypoint", "[path]")
{
  const auto path = control::Path::through_waypoints(l_turn, control::PathClosure::open);

  for (const auto& waypoint : l_turn) {
    const auto point = path.sample(path.project(waypoint.x, waypoint.y));
    CHECK(std::hypot(point.x - waypoint.x, point.y - waypoint.y) < 0.01);
  }
}

TEST_CASE("An L-shaped course ends heading 90 degrees left", "[path]")
{
  const auto path = control::Path::through_waypoints(l_turn, control::PathClosure::open);

  CHECK(path.sample(path.length()).yaw == Approx(std::numbers::pi / 2.0).margin(0.02));
}

TEST_CASE("A closed loop around a circle approximates its circumference", "[path]")
{
  CHECK(circle_path().length() == Approx(2.0 * std::numbers::pi * circle_radius).epsilon(0.01));
}

TEST_CASE("Total turning over one closed lap is a full revolution", "[path]")
{
  const auto path = circle_path();
  const auto points = path.points();
  double turning = 0.0;
  for (std::size_t i = 1; i < points.size(); ++i) {
    turning += points[i].curvature * (points[i].distance - points[i - 1].distance);
  }

  CHECK(turning == Approx(2.0 * std::numbers::pi).epsilon(0.01));
}

TEST_CASE("Local curvature stays within 20% of the inverse radius despite C1 spline ripple", "[path]")
{
  const auto path = circle_path();
  for (const auto& point : path.points()) { CHECK(point.curvature == Approx(1.0 / circle_radius).epsilon(0.20)); }
}

TEST_CASE("Sampling a closed path wraps around the loop", "[path]")
{
  const auto path = circle_path();
  const auto wrapped = path.sample(path.length() + 1.0);
  const auto direct = path.sample(1.0);

  CHECK(wrapped.x == Approx(direct.x));
  CHECK(wrapped.y == Approx(direct.y));
}

TEST_CASE("A windowed projection search stays near its hint", "[path]")
{
  const auto path = circle_path();
  const auto point = path.sample(20.0);

  CHECK(path.project(point.x, point.y, 19.0, 5.0) == Approx(20.0).margin(0.05));
}

TEST_CASE("A path's curvature increases into a left turn and decreases out of it", "[path][curvature_rate]")
{
  const auto path = control::Path::through_waypoints(l_turn, control::PathClosure::open);
  const auto points = path.points();
  const auto sharpest = std::ranges::max_element(points, {}, &control::PathPoint::curvature);
  const auto fastest_increase = std::ranges::max_element(points, {}, &control::PathPoint::curvature_rate);
  const auto fastest_decrease = std::ranges::min_element(points, {}, &control::PathPoint::curvature_rate);

  CHECK(fastest_increase->curvature_rate > 0.0);
  CHECK(fastest_decrease->curvature_rate < 0.0);
  CHECK(fastest_increase->distance < sharpest->distance);
  CHECK(fastest_decrease->distance > sharpest->distance);
}

TEST_CASE("A straight path's curvature does not change", "[path][curvature_rate]")
{
  for (const auto& point : straight_path().points()) { CHECK(point.curvature_rate == Approx(0.0).margin(1e-9)); }
}

TEST_CASE("Sampling a path between its points interpolates the curvature rate", "[path][curvature_rate]")
{
  const auto path = control::Path::through_waypoints(l_turn, control::PathClosure::open);
  const auto& before = path.points()[150];
  const auto& after = path.points()[151];

  const auto between = path.sample(0.5 * (before.distance + after.distance));

  CHECK(between.curvature_rate == Approx(0.5 * (before.curvature_rate + after.curvature_rate)));
}

TEST_CASE("A projection on a closed path finds a point just before its seam", "[path]")
{
  const auto path = circle_path();
  const double expected = path.length() - 0.03;
  const auto point = path.sample(expected);

  for (const double hint : { 0.0, 0.02, path.length() - 0.02 }) {
    const double projected = path.project(point.x, point.y, hint, 5.0);
    CHECK(std::remainder(projected - expected, path.length()) == Approx(0.0).margin(1e-3));
  }
}

TEST_CASE("A projection on a closed path finds a point just after its seam", "[path]")
{
  const auto path = circle_path();
  const double expected = 0.03;
  const auto point = path.sample(expected);

  for (const double hint : { 0.0, 0.02, path.length() - 0.02 }) {
    const double projected = path.project(point.x, point.y, hint, 5.0);
    CHECK(std::remainder(projected - expected, path.length()) == Approx(0.0).margin(1e-3));
  }
}
