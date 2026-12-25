#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <vector>

#include "planning/route_gate.hpp"

using Catch::Approx;

namespace {
const control::SpeedProfileParams profile{
  .cruise_speed = 5.0, .max_lateral_acceleration = 2.0, .max_acceleration = 1.5, .max_deceleration = 2.0
};

auto request(std::vector<control::Waypoint> waypoints, planning::RouteMode mode = planning::RouteMode::replace)
  -> planning::RouteRequest
{
  return { .waypoints = std::move(waypoints), .closure = control::PathClosure::open, .mode = mode };
}

auto preview_of(const planning::RouteRequest& route, const control::SpeedProfileParams& params = profile)
  -> planning::RoutePreview
{
  return planning::preview_route(route, control::Course{ route.waypoints, route.closure, params }, {});
}

const std::vector<control::Waypoint> straight{ { 0, 0 }, { 100, 0 } };
const std::vector<control::Waypoint> corrected{ { 0, 0 }, { 50, 20 } };
}// namespace

TEST_CASE("With approval required, a submitted route waits as the pending course and is not released", "[route_gate]")
{
  planning::RouteGate gate{ false };

  const auto released = gate.submit(preview_of(request(straight)));

  CHECK_FALSE(released.has_value());
  REQUIRE(gate.pending().has_value());
  CHECK(gate.pending()->request.waypoints.size() == 2);
}

TEST_CASE("Approve releases the pending route and clears it", "[route_gate]")
{
  planning::RouteGate gate{ false };
  (void)gate.submit(preview_of(request(straight, planning::RouteMode::append)));

  const auto released = gate.approve();

  REQUIRE(released.has_value());
  CHECK(released->request.mode == planning::RouteMode::append);
  CHECK(released->request.waypoints.back().x == Approx(100.0));
  CHECK_FALSE(gate.pending().has_value());
}

TEST_CASE("Reject drops the pending route and gives it back for editing", "[route_gate]")
{
  planning::RouteGate gate{ false };
  (void)gate.submit(preview_of(request(straight)));

  const auto rejected = gate.reject();

  REQUIRE(rejected.has_value());
  CHECK(rejected->waypoints.back().x == Approx(100.0));
  CHECK_FALSE(gate.pending().has_value());
  CHECK_FALSE(gate.approve().has_value());
}

TEST_CASE("With no pending route, approve and reject release nothing", "[route_gate]")
{
  planning::RouteGate gate{ false };

  CHECK_FALSE(gate.approve().has_value());
  CHECK_FALSE(gate.reject().has_value());
}

TEST_CASE("A newer route takes the place of the pending one", "[route_gate]")
{
  planning::RouteGate gate{ false };
  (void)gate.submit(preview_of(request(straight)));

  (void)gate.submit(preview_of(request(corrected)));

  REQUIRE(gate.pending().has_value());
  CHECK(gate.pending()->request.waypoints.back().y == Approx(20.0));
}

TEST_CASE("With auto-approve, a submitted route is released at once and nothing waits", "[route_gate]")
{
  planning::RouteGate gate{ true };

  const auto released = gate.submit(preview_of(request(straight)));

  REQUIRE(released.has_value());
  CHECK(released->request.waypoints.back().x == Approx(100.0));
  CHECK_FALSE(gate.pending().has_value());
}

TEST_CASE("The preview of a route that turns tighter than the vehicle can names the waypoint that it misses",
  "[route_gate]")
{
  auto tight = profile;
  tight.min_turning_radius = 10.0;
  tight.turn_tolerance = 1.0;
  // A hairpin 4 m wide: the vehicle cannot turn within it.
  const auto route = request({ { 0, 0 }, { 30, 0 }, { 32, 2 }, { 30, 4 }, { 0, 4 } });

  const auto preview = preview_of(route, tight);

  REQUIRE(preview.impasse.has_value());
  CHECK(preview.impasse->kind == control::ImpasseKind::turn);
  CHECK(preview.impasse->miss > 1.0);
  CHECK_FALSE(preview.traversable());
}

TEST_CASE("The preview of a route on known ground that the vehicle can climb is traversable", "[route_gate]")
{
  auto known = profile;
  known.ground = control::GroundCapability{ .terrain = control::Terrain{ .grade_east = 0.05 },
    .body = { .rolling_resistance = 0.0, .drag_area = 0.0 },
    .limits = { .max_acceleration = 3.0, .max_deceleration = 6.0, .max_speed = 20.0 } };

  const auto preview = preview_of(request(straight), known);

  CHECK(preview.ground_known);
  CHECK_FALSE(preview.impasse.has_value());
  CHECK(preview.traversable());
}

TEST_CASE("The preview of a climb beyond the grip that the vehicle learned is impassable", "[route_gate]")
{
  auto known = profile;
  known.ground = control::GroundCapability{ .terrain = control::Terrain{ .grade_east = 0.12 },
    .body = { .rolling_resistance = 0.0, .drag_area = 0.0 },
    .limits = { .max_acceleration = 3.0, .max_deceleration = 6.0, .max_speed = 20.0 } };
  const auto route = request(straight);

  const auto preview = planning::preview_route(route, control::Course{ route.waypoints, route.closure, known }, { .grip = 1.0 });

  REQUIRE(preview.impasse.has_value());
  CHECK(preview.impasse->kind == control::ImpasseKind::climb);
}

TEST_CASE("The preview gives the length of the path and the time to drive it from rest", "[route_gate]")
{
  // 100 m at a cruise of 5 m/s: 3.3 s to reach cruise, 2.5 s to stop, and 85.4 m at cruise.
  const auto preview = preview_of(request(straight));

  CHECK(preview.length == Approx(100.0).epsilon(0.001));
  REQUIRE(preview.time.has_value());
  CHECK(*preview.time == Approx(5.0 / 1.5 + 5.0 / 2.0 + (100.0 - 8.33 - 6.25) / 5.0).epsilon(0.02));
}

TEST_CASE("The time from rest of a vehicle with a drive swing covers the whole path", "[route_gate]")
{
  // The drive takes time to swing from holding speed to the brakes. The plan still moves up to the end.
  auto swinging = profile;
  swinging.drive_swing_rate = 2.5;
  swinging.ground = control::GroundCapability{ .terrain = control::Terrain{},
    .body = { .rolling_resistance = 0.02, .drag_area = 0.0 },
    .limits = { .max_acceleration = 3.0, .max_deceleration = 6.0, .max_speed = 20.0 } };
  const control::Course course{ straight, control::PathClosure::open, swinging };

  const auto time = planning::drive_time(course);

  // The swing makes the braking start sooner: slower than the time with no swing, but not by much.
  const double without_swing = 5.0 / 1.5 + 5.0 / 2.0 + (100.0 - 8.33 - 6.25) / 5.0;
  REQUIRE(time.has_value());
  CHECK(*time > without_swing);
  CHECK(*time < 1.5 * without_swing);
}

TEST_CASE("A route where the plan never leaves rest has no time from rest", "[route_gate]")
{
  // Ice across a 15% side slope: the plan gives no speed anywhere on the path.
  auto stuck = profile;
  stuck.ground = control::GroundCapability{ .terrain = control::Terrain{ .grade_north = 0.15 },
    .body = { .rolling_resistance = 0.02, .drag_area = 0.0, .traction_coefficient = 0.1 },
    .limits = { .max_acceleration = 3.0, .max_deceleration = 6.0, .max_speed = 20.0 } };
  const control::Course course{ straight, control::PathClosure::open, stuck };
  REQUIRE(std::ranges::all_of(course.speeds(), [](double speed) { return speed == 0.0; }));

  CHECK_FALSE(planning::drive_time(course).has_value());
}

namespace {
auto map_verdict(std::optional<double> lethal_at) -> planning::MapVerdict
{
  planning::MapVerdict verdict{ .cost = { .length = 100.0, .highest = 40.0, .mean = 12.0, .first_lethal = lethal_at },
    .impasse = std::nullopt };
  if (lethal_at) {
    verdict.impasse = control::Impasse{ .distance = *lethal_at, .grade = 0.0, .kind = control::ImpasseKind::lethal_ground };
  }
  return verdict;
}

auto preview_on_map(const planning::RouteRequest& route,
  const planning::MapVerdict& verdict,
  const control::SpeedProfileParams& params = profile) -> planning::RoutePreview
{
  return planning::preview_route(route, control::Course{ route.waypoints, route.closure, params }, {}, verdict);
}
}// namespace

TEST_CASE("The preview of a route across lethal ground on the planner's map is impassable there", "[route_gate]")
{
  const auto preview = preview_on_map(request(straight), map_verdict(40.0));

  REQUIRE(preview.impasse.has_value());
  CHECK(preview.impasse->kind == control::ImpasseKind::lethal_ground);
  CHECK(preview.impasse->distance == Approx(40.0));
  CHECK_FALSE(preview.traversable());
}

TEST_CASE("The preview gives the route cost from the planner's map", "[route_gate]")
{
  const auto preview = preview_on_map(request(straight), map_verdict(std::nullopt));

  REQUIRE(preview.cost.has_value());
  CHECK(preview.cost->mean == Approx(12.0));
  CHECK(preview.cost->highest == Approx(40.0));
  CHECK(preview.traversable());
}

TEST_CASE("The preview names the impasse on the course when it comes before the lethal ground", "[route_gate]")
{
  auto tight = profile;
  tight.min_turning_radius = 10.0;
  tight.turn_tolerance = 1.0;
  const auto route = request({ { 0, 0 }, { 30, 0 }, { 32, 2 }, { 30, 4 }, { 0, 4 } });

  const auto preview = preview_on_map(route, map_verdict(60.0), tight);

  REQUIRE(preview.impasse.has_value());
  CHECK(preview.impasse->kind == control::ImpasseKind::turn);
}

TEST_CASE("The preview without a planner's map has no route cost", "[route_gate]")
{
  CHECK_FALSE(preview_of(request(straight)).cost.has_value());
}
