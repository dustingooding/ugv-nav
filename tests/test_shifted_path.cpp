#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <numbers>
#include <vector>

#include "control/shifted_path.hpp"

using Catch::Approx;
using control::PathShift;
using control::ShiftedPath;
using control::ShiftProblemKind;

namespace {
constexpr double window = 60.0;// [m]
const costmap::Footprint two_meter_square{ { { -1.0, -1.0 }, { 1.0, -1.0 }, { 1.0, 1.0 }, { -1.0, 1.0 } } };

auto east() -> control::Path
{
  return control::Path::through_waypoints(
    std::vector<control::Waypoint>{ { 0.0, 0.0 }, { 100.0, 0.0 } }, control::PathClosure::open);
}

constexpr double radius = 20.0;// [m]

// A circle to the left, from (0, 0) toward the east.
auto circle() -> control::Path
{
  std::vector<control::Waypoint> waypoints;
  for (int i = 0; i < 24; ++i) {
    const double angle = 2.0 * std::numbers::pi * i / 24.0;
    waypoints.push_back({ radius * std::sin(angle), radius * (1.0 - std::cos(angle)) });
  }
  return control::Path::through_waypoints(waypoints, control::PathClosure::closed);
}

constexpr double step = 0.1;// [m] of the lattice to the side

auto constant(double offset) -> PathShift
{
  return { .lattice = { .station = 3.0, .offset_step = step, .most_slope = 3 },
    .states = { { .offset = static_cast<int>(std::lround(offset / step)) } } };
}

// Goes `steps` of 0.1 m to the left or the right, from 6 m on, in 12 m, and stays there.
auto sideways(int steps) -> PathShift
{
  auto shift = constant(0.0);
  shift.lattice.station = 6.0;
  shift.first = 1;
  shift.states = { {}, { .offset = steps / 2, .slope = steps / 2 }, { .offset = steps } };
  return shift;
}

auto profile() -> control::SpeedProfileParams
{
  return { .cruise_speed = 8.0, .max_lateral_acceleration = 2.5, .max_deceleration = 2.0, .min_turning_radius = 5.0 };
}

// A map of 200 m around the origin with a value for each point.
auto map_with(const costmap::CostLayer& layer) -> costmap::Costmap
{
  costmap::Costmap map{ costmap::GridGeometry{
                          .origin_x = -100.0, .origin_y = -100.0, .resolution = 0.5, .columns = 400, .rows = 400 },
    costmap::CostmapParams{},
    two_meter_square };
  map.set_layer("ground", layer);
  map.rebuild();
  return map;
}

auto kind_of(const std::optional<control::ShiftProblem>& problem) -> std::optional<ShiftProblemKind>
{
  return problem.transform([](const auto& found) { return found.kind; });
}
}// namespace

TEST_CASE("Shifted path: no shift gives the designated path", "[shifted_path]")
{
  const auto path = circle();
  const auto shifted = ShiftedPath::along(path, constant(0.0), 10.0, 50.0).value();

  CHECK(shifted.path().length() == Approx(40.0).margin(0.01));
  for (const double driven : { 0.0, 12.3, 39.0 }) {
    CAPTURE(driven);
    const auto point = shifted.path().sample(driven);
    const auto expected = path.sample(10.0 + driven);
    CHECK(point.x == Approx(expected.x).margin(0.01));
    CHECK(point.y == Approx(expected.y).margin(0.01));
    CHECK(std::remainder(point.yaw - expected.yaw, 2.0 * std::numbers::pi) == Approx(0.0).margin(0.01));
    CHECK(point.curvature == Approx(expected.curvature).margin(1e-3));
  }
}

TEST_CASE("Shifted path: the outside of a turn is longer and turns less", "[shifted_path]")
{
  const auto path = circle();
  const auto shifted = ShiftedPath::along(path, constant(-4.0), 0.0, 30.0).value();

  CHECK(shifted.path().length() == Approx(30.0 * 24.0 / radius).epsilon(0.01));
  CHECK(shifted.path().sample(18.0).curvature == Approx(1.0 / 24.0).epsilon(0.02));
  CHECK(shifted.designated_distance(12.0) == Approx(10.0).epsilon(0.01));
  CHECK(shifted.driven_distance(10.0) == Approx(12.0).epsilon(0.01));
}

TEST_CASE("Shifted path: its heading and its curvature are those of its points", "[shifted_path]")
{
  const auto shifted = ShiftedPath::along(circle(), sideways(20), 0.0, 40.0).value();

  constexpr double apart = 0.2;// [m]
  // Between the stations, where the bend of the shift changes at once.
  for (double driven = 1.25; driven < shifted.path().length() - 1.0; driven += 0.5) {
    CAPTURE(driven);
    const auto before = shifted.path().sample(driven - 0.5 * apart);
    const auto here = shifted.path().sample(driven);
    const auto after = shifted.path().sample(driven + 0.5 * apart);
    CHECK(std::hypot(after.x - before.x, after.y - before.y) == Approx(apart).epsilon(0.01));
    const double heading = std::atan2(after.y - before.y, after.x - before.x);
    CHECK(std::remainder(here.yaw - heading, 2.0 * std::numbers::pi) == Approx(0.0).margin(0.01));
    const double turned = std::remainder(after.yaw - before.yaw, 2.0 * std::numbers::pi);
    CHECK(here.curvature == Approx(turned / apart).margin(0.015));
  }
}

TEST_CASE("Shifted path: it goes on over the seam of a closed path", "[shifted_path]")
{
  const auto path = circle();
  const auto shifted = ShiftedPath::along(path, constant(-1.0), path.length() - 10.0, path.length() + 10.0).value();

  const auto at_seam = shifted.path().sample(shifted.driven_distance(path.length()));
  CHECK(at_seam.x == Approx(0.0).margin(0.05));
  CHECK(at_seam.y == Approx(-1.0).margin(0.05));
}

TEST_CASE("Shifted path: it ends where an open path ends", "[shifted_path]")
{
  const auto shifted = ShiftedPath::along(east(), constant(1.0), 80.0, 140.0).value();
  CHECK(shifted.path().length() == Approx(20.0).margin(0.01));
}

TEST_CASE("Shifted path: there is none past the center of a turn", "[shifted_path]")
{
  CHECK_FALSE(ShiftedPath::along(circle(), constant(radius + 1.0), 0.0, 20.0));
}

TEST_CASE("Shift check: a gentle shift on free ground has no problem", "[shifted_path]")
{
  const auto map = map_with([](costmap::Point) { return costmap::Estimate{ .value = 5.0, .confidence = 1.0 }; });
  CHECK_FALSE(control::problem_of(
    east(), sideways(20), 0.0, window, { .local_costmap = &map, .profile = profile(), .speed = 5.0 }));
}

TEST_CASE("Shift check: ground called lethal beside the path is a problem at any confidence", "[shifted_path]")
{
  for (const double confidence : { 1.0, 0.3 }) {
    CAPTURE(confidence);
    const auto map = map_with([&](costmap::Point center) {
      const bool rock = std::abs(center.x - 30.0) < 1.0 and std::abs(center.y - 3.5) < 1.0;
      return costmap::Estimate{ .value = rock ? costmap::lethal : 5.0, .confidence = rock ? confidence : 1.0 };
    });
    const control::ShiftChecks checks{ .local_costmap = &map, .profile = profile() };

    const auto problem = control::problem_of(east(), sideways(20), 0.0, window, checks);
    REQUIRE(kind_of(problem) == ShiftProblemKind::lethal_ground);
    CHECK(problem->distance == Approx(28.0).margin(0.5));
    CHECK_FALSE(control::problem_of(east(), sideways(-20), 0.0, window, checks));
  }
}

TEST_CASE("Shift check: the ground on the path itself is no problem of the shift", "[shifted_path]")
{
  const auto map = map_with([](costmap::Point center) {
    const bool rock = std::abs(center.x - 4.0) < 1.0 and std::abs(center.y) < 1.0;
    return costmap::Estimate{ .value = rock ? costmap::lethal : 5.0, .confidence = 1.0 };
  });
  CHECK_FALSE(
    control::problem_of(east(), sideways(20), 0.0, window, { .local_costmap = &map, .profile = profile() }));
}

TEST_CASE("Shift check: the local map is in its own frame", "[shifted_path]")
{
  const auto map = map_with([](costmap::Point center) {
    const bool rock = std::abs(center.x - 30.0) < 1.0 and std::abs(center.y - 23.5) < 1.0;
    return costmap::Estimate{ .value = rock ? costmap::lethal : 5.0, .confidence = 1.0 };
  });
  control::ShiftChecks checks{ .local_costmap = &map, .profile = profile() };
  CHECK_FALSE(control::problem_of(east(), sideways(20), 0.0, window, checks));
  checks.map_to_odom.translation = { 0.0, 20.0 };
  CHECK(kind_of(control::problem_of(east(), sideways(20), 0.0, window, checks)) == ShiftProblemKind::lethal_ground);
}

TEST_CASE("Shift check: a shift off the local map is a problem", "[shifted_path]")
{
  const auto map = map_with([](costmap::Point) { return costmap::Estimate{ .value = 5.0, .confidence = 1.0 }; });
  control::ShiftChecks checks{ .local_costmap = &map, .profile = profile() };
  checks.map_to_odom.translation = { 60.0, 0.0 };

  const auto problem = control::problem_of(east(), sideways(20), 0.0, window, checks);
  REQUIRE(kind_of(problem) == ShiftProblemKind::off_map);
  CHECK(problem->distance == Approx(39.0).margin(0.5));
  CHECK_FALSE(control::problem_of(east(), constant(0.0), 0.0, window, checks));
}

TEST_CASE("Shift check: a shift keeps its outline the margin from a zone", "[shifted_path]")
{
  control::ZoneGuard zones;
  zones.set_zones({ { "pond", costmap::ZoneKind::keep_out, { { 30.0, 4.0 }, { 40.0, 4.0 }, { 40.0, 9.0 }, { 30.0, 9.0 } } } },
    two_meter_square);
  control::ShiftChecks checks{ .zones = &zones, .zone_margin = 0.5, .profile = profile() };

  CHECK_FALSE(control::problem_of(east(), sideways(20), 0.0, window, checks));
  checks.zone_margin = 1.5;
  CHECK(kind_of(control::problem_of(east(), sideways(20), 0.0, window, checks)) == ShiftProblemKind::zone);
}

TEST_CASE("Shift check: a turn tighter than the vehicle can make is a problem", "[shifted_path]")
{
  auto params = profile();
  params.min_turning_radius = 18.0;
  CHECK(kind_of(control::problem_of(circle(), constant(4.0), 0.0, 40.0, { .profile = params }))
        == ShiftProblemKind::tight_turn);
  CHECK_FALSE(control::problem_of(circle(), constant(-4.0), 0.0, 40.0, { .profile = params }));
  CHECK(kind_of(control::problem_of(circle(), constant(radius + 1.0), 0.0, 40.0, { .profile = params }))
        == ShiftProblemKind::tight_turn);
}

TEST_CASE("Shift check: a vehicle that is too fast to slow for the shift has a problem", "[shifted_path]")
{
  // The shift bends at 1/15 of 1/m: 2.5 m/s² to the side at 6.1 m/s.
  auto sharp = sideways(6);
  sharp.first = 3;
  sharp.lattice = { .station = 3.0, .offset_step = 0.3, .most_slope = 3 };
  sharp.states = { {}, { .offset = 1, .slope = 1 }, { .offset = 2 } };

  const control::ShiftChecks slow{ .profile = profile(), .speed = 5.0 };
  const control::ShiftChecks fast{ .profile = profile(), .speed = 8.0 };
  CHECK_FALSE(control::problem_of(east(), sharp, 8.5, window, slow));
  CHECK(kind_of(control::problem_of(east(), sharp, 8.5, window, fast)) == ShiftProblemKind::too_fast);
  CHECK_FALSE(control::problem_of(east(), sharp, 0.0, window, fast));
}

TEST_CASE("Shift check: a slope that the vehicle cannot hold at rest is a problem, whatever its momentum", "[shifted_path]")
{
  auto params = profile();
  // A hill beside the path. The vehicle holds no slope of it, because the ground is ice.
  params.ground = control::GroundCapability{
    .terrain = control::Terrain{ .hills = { { .x = 60.0, .y = 15.0, .height = 4.0, .radius = 6.0 } } },
    .body = { .mass = 1000.0, .traction_coefficient = 0.9 },
    .limits = { .max_acceleration = 3.0, .max_deceleration = 5.0 },
    .surface = { .grip = 0.25 }
  };
  auto shift = sideways(20);
  shift.lattice.offset_step = 0.4;
  shift.lattice.station = 12.0;
  CHECK_FALSE(control::problem_of(east(), constant(0.0), 0.0, 80.0, { .profile = params }));
  CHECK(kind_of(control::problem_of(east(), shift, 0.0, 80.0, { .profile = params })) == ShiftProblemKind::impasse);
}

TEST_CASE("Shift check: ground too heavy to start on is a problem", "[shifted_path]")
{
  auto params = profile();
  params.ground = control::GroundCapability{ .body = { .mass = 1000.0, .rolling_resistance = 0.05, .traction_coefficient = 0.9 },
    .limits = { .max_acceleration = 3.0, .max_deceleration = 5.0 },
    .surface = { .patches = { { .x = 40.0, .y = 6.0, .radius = 1.5, .grip = 0.3, .drag = 8.0 } } } };
  auto shift = sideways(20);
  shift.lattice.offset_step = 0.3;
  shift.lattice.station = 9.0;
  CHECK_FALSE(control::problem_of(east(), constant(0.0), 0.0, 80.0, { .profile = params, .speed = 8.0 }));
  CHECK(kind_of(control::problem_of(east(), shift, 0.0, 80.0, { .profile = params })) == ShiftProblemKind::impasse);
}
