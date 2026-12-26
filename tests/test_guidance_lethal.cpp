#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <memory>
#include <numbers>

#include "control/guidance_runner.hpp"

using Catch::Approx;

namespace {
constexpr int steps = 60;
constexpr double dt = 0.1;
constexpr double wall_x = 50.0;// [m] the lethal cells cover x from 49.5 to 50.5 m

// A 2 m square vehicle on free ground, with a lethal wall across the route.
auto ground_with_wall(costmap::Point center) -> costmap::Estimate
{
  if (std::abs(center.x - wall_x) < 0.5) { return { .value = costmap::lethal, .confidence = 1.0 }; }
  return { .value = 0.0, .confidence = 1.0 };
}

// The same wall, as a map with moderate confidence states it.
auto ground_with_probable_wall(costmap::Point center) -> costmap::Estimate
{
  return { .value = ground_with_wall(center).value, .confidence = 0.6 };
}

auto free_ground(costmap::Point) -> costmap::Estimate { return { .value = 0.0, .confidence = 1.0 }; }

// A 60 m local window of 0.5 m cells around the start.
auto local_costmap(costmap::CostLayer layer) -> std::shared_ptr<costmap::Costmap>
{
  auto map = std::make_shared<costmap::Costmap>(
    costmap::GridGeometry::covering({ .x = -30.0, .y = -30.0 }, { .x = 30.0, .y = 30.0 }, 0.5),
    costmap::CostmapParams{},
    costmap::Footprint{ .outline = { { -1.0, -1.0 }, { 1.0, -1.0 }, { 1.0, 1.0 }, { -1.0, 1.0 } } });
  map->set_layer("ground", std::move(layer));
  map->rebuild();
  return map;
}

auto runner_on_route(std::shared_ptr<costmap::Costmap> map) -> control::GuidanceRunner
{
  control::GuidanceRunner runner{ control::GuidanceParams{ .lethal_margin = 1.0 } };
  runner.follow_waypoints({ { 0.0, 0.0 }, { 100.0, 0.0 } },
    control::PathClosure::open,
    control::SpeedProfileParams{ .cruise_speed = 8.0, .max_deceleration = 2.0, .turning_radius = 3.0 });
  runner.set_local_costmap(std::move(map));
  return runner;
}

auto at(double x, double speed, double time = 0.0) -> control::GuidanceObservation
{
  return { .estimate = control::exact_estimate({ .x = x, .y = 0.0, .yaw = 0.0, .speed = speed }, time) };
}
}// namespace

TEST_CASE("Guidance stops short of lethal ground on its course by the outline and the margin", "[guidance][lethal]")
{
  auto runner = runner_on_route(local_costmap(ground_with_wall));

  const auto reference = runner.update(at(30.0, 8.0), steps, dt);

  // The front of the outline (1 m ahead of base_link) reaches the wall at 48.5 m. The margin takes 1 m more.
  for (const auto& point : reference.points) { CHECK(point.x <= 47.5 + 0.3); }
  CHECK(reference.points.back().speed == Approx(0.0).margin(1e-6));
}

TEST_CASE("Guidance reports lethal ground on its course as a block", "[guidance][lethal]")
{
  auto runner = runner_on_route(local_costmap(ground_with_wall));

  (void)runner.update(at(30.0, 8.0), steps, dt);

  REQUIRE(runner.status().blocked.has_value());
  CHECK(runner.status().blocked->kind == control::ImpasseKind::lethal_ground);
  CHECK(runner.status().blocked->distance == Approx(48.5).margin(0.3));
}

TEST_CASE("Guidance with no lethal ground on its course plans as it does without a map", "[guidance][lethal]")
{
  auto with_map = runner_on_route(local_costmap(free_ground));
  control::GuidanceRunner without_map{ control::GuidanceParams{ .lethal_margin = 1.0 } };
  without_map.follow_waypoints({ { 0.0, 0.0 }, { 100.0, 0.0 } },
    control::PathClosure::open,
    control::SpeedProfileParams{ .cruise_speed = 8.0, .max_deceleration = 2.0, .turning_radius = 3.0 });

  const auto planned = with_map.update(at(30.0, 8.0), steps, dt);
  const auto expected = without_map.update(at(30.0, 8.0), steps, dt);

  CHECK_FALSE(with_map.status().blocked.has_value());
  REQUIRE(planned.points.size() == expected.points.size());
  for (std::size_t k = 0; k < planned.points.size(); ++k) {
    CHECK(planned.points[k].speed == Approx(expected.points[k].speed));
  }
}

TEST_CASE("Guidance holds the vehicle on the brakes once it is at rest short of lethal ground", "[guidance][lethal]")
{
  auto runner = runner_on_route(local_costmap(ground_with_wall));

  const auto reference = runner.update(at(47.4, 0.0), steps, dt);

  CHECK(reference.tracking == control::TrackingMode::hold);
  CHECK(runner.status().blocked.has_value());
}

TEST_CASE("Guidance reports that it holds the vehicle short of lethal ground", "[guidance][lethal]")
{
  auto runner = runner_on_route(local_costmap(ground_with_wall));

  (void)runner.update(at(47.4, 2.0), steps, dt);
  const bool held_while_driving = runner.status().held_short;
  (void)runner.update(at(47.4, 0.0), steps, dt);

  CHECK_FALSE(held_while_driving);
  CHECK(runner.status().held_short);
}

TEST_CASE("Guidance goes on when the lethal ground clears from its local map", "[guidance][lethal]")
{
  auto map = local_costmap(ground_with_wall);
  auto runner = runner_on_route(map);
  (void)runner.update(at(47.4, 0.0), steps, dt);

  map->set_layer("ground", free_ground);
  map->rebuild();
  const auto reference = runner.update(at(47.4, 0.0), steps, dt);

  CHECK_FALSE(runner.status().blocked.has_value());
  CHECK(reference.tracking == control::TrackingMode::position);
  CHECK(reference.points.back().x > 50.0);
}

TEST_CASE("Guidance moves its local map with the vehicle", "[guidance][lethal]")
{
  auto map = local_costmap(free_ground);
  auto runner = runner_on_route(map);

  (void)runner.update(at(30.0, 8.0), steps, dt);

  const auto& geometry = map->geometry();
  CHECK(geometry.origin_x + 0.5 * geometry.resolution * geometry.columns == Approx(30.0).margin(0.5));
}

TEST_CASE("Guidance names the lethal ground ahead in its impasse report while it holds short of it", "[guidance][lethal]")
{
  auto runner = runner_on_route(local_costmap(ground_with_wall));

  for (double time = 0.0; time < 10.0 and runner.status().impasse_reports.empty(); time += dt) {
    (void)runner.update(at(47.4, 0.0, time), steps, dt);
  }

  REQUIRE_FALSE(runner.status().impasse_reports.empty());
  const auto& report = runner.status().impasse_reports.front();
  REQUIRE(report.blocked.has_value());
  CHECK(report.blocked->kind == control::ImpasseKind::lethal_ground);
  CHECK(report.blocked->distance == Approx(48.5).margin(0.3));
}

TEST_CASE("Park stops short of lethal ground that is nearer than a comfortable stop", "[guidance][lethal][gear]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{ .lethal_margin = 1.0 } };
  runner.follow_waypoints({ { 0.0, 0.0 }, { 100.0, 0.0 } },
    control::PathClosure::open,
    control::SpeedProfileParams{ .cruise_speed = 8.0,
      .max_deceleration = 2.0,
      .turning_radius = 3.0,
      .ground = control::GroundCapability{ .limits = { .max_deceleration = 6.0 } } });
  runner.set_local_costmap(local_costmap(ground_with_wall));
  runner.set_gear(control::Gear::park);

  const auto reference = runner.update(at(39.5, 8.0), steps, dt);

  CHECK(reference.points.back().speed == Approx(0.0).margin(1e-6));
  CHECK(reference.points.back().x < 48.5);
  CHECK(runner.status().urgent_stop);
}

namespace {
// A runner on a heading command [rad], with a wall across x = 50 m.
auto runner_on_heading(double heading,
  double speed = 5.0,
  double min_turning_radius = 3.0,
  costmap::CostLayer ground = ground_with_wall) -> control::GuidanceRunner
{
  control::GuidanceRunner runner{ control::GuidanceParams{ .lethal_margin = 1.0 } };
  runner.set_speed_profile(control::SpeedProfileParams{ .cruise_speed = 8.0,
    .max_deceleration = 2.0,
    .turning_radius = min_turning_radius,
    .min_turning_radius = min_turning_radius });
  runner.set_local_costmap(local_costmap(std::move(ground)));
  runner.command_heading_speed({ .heading = heading, .speed = speed });
  return runner;
}
}// namespace

TEST_CASE("A heading command stops short of lethal ground on its heading by the outline and the margin",
  "[guidance][lethal][heading]")
{
  auto runner = runner_on_heading(0.0);

  const auto reference = runner.update(at(42.0, 5.0), steps, dt);

  REQUIRE(runner.status().blocked.has_value());
  CHECK(runner.status().blocked->kind == control::ImpasseKind::lethal_ground);
  CHECK(runner.status().blocked->distance == Approx(6.5).margin(0.3));
  for (const auto& point : reference.points) { CHECK(point.x <= 47.5 + 0.3); }
  CHECK(reference.points.back().speed == Approx(0.0).margin(1e-6));
}

TEST_CASE("A heading command stops short of ground that the map calls lethal with moderate confidence",
  "[guidance][lethal][heading]")
{
  auto runner = runner_on_heading(0.0, 5.0, 3.0, ground_with_probable_wall);

  const auto reference = runner.update(at(42.0, 5.0), steps, dt);

  REQUIRE(runner.status().blocked.has_value());
  CHECK(runner.status().blocked->kind == control::ImpasseKind::lethal_ground);
  CHECK(runner.status().blocked->distance == Approx(6.5).margin(0.3));
  CHECK(reference.points.back().speed == Approx(0.0).margin(1e-6));
}

TEST_CASE("On a route, the guidance drives on over ground that the map calls lethal with moderate confidence",
  "[guidance][lethal]")
{
  auto runner = runner_on_route(local_costmap(ground_with_probable_wall));

  const auto reference = runner.update(at(42.0, 5.0), steps, dt);

  CHECK_FALSE(runner.status().blocked.has_value());
  CHECK(reference.points.back().x > 50.0);
}

TEST_CASE("A heading command holds at rest short of lethal ground, and drives on when it leads away",
  "[guidance][lethal][heading]")
{
  auto runner = runner_on_heading(0.0, 5.0, 0.0);
  const auto held = runner.update(at(47.4, 0.0), steps, dt);
  CHECK(held.tracking == control::TrackingMode::hold);
  CHECK(runner.status().held_short);

  runner.command_heading_speed({ .heading = 3.0, .speed = 5.0 });
  const auto away = runner.update(at(47.4, 0.0), steps, dt);

  CHECK_FALSE(runner.status().held_short);
  CHECK_FALSE(runner.status().blocked.has_value());
  CHECK(away.tracking != control::TrackingMode::hold);
}

TEST_CASE("A heading command counts the turn onto the heading: a turn into lethal ground is blocked",
  "[guidance][lethal][heading]")
{
  auto runner = runner_on_heading(3.0);

  (void)runner.update(at(47.4, 0.0), steps, dt);

  REQUIRE(runner.status().blocked.has_value());
  CHECK(runner.status().blocked->kind == control::ImpasseKind::lethal_ground);
}

TEST_CASE("A vehicle that turns away from lethal ground slows until it can stop on the heading that it has",
  "[guidance][lethal][heading]")
{
  auto near = runner_on_heading(1.5, 8.0);
  auto far = runner_on_heading(1.5, 8.0);

  const auto slowed = near.update(at(33.0, 5.0), steps, dt);
  const auto free = far.update(at(0.0, 5.0), steps, dt);

  CHECK_FALSE(near.status().blocked.has_value());
  CHECK(slowed.points.back().speed < free.points.back().speed - 0.3);
}

TEST_CASE("A heading command brakes with an urgent stop when lethal ground is nearer than the planned braking",
  "[guidance][lethal][heading]")
{
  auto runner = runner_on_heading(0.0, 8.0);

  (void)runner.update(at(42.0, 8.0), steps, dt);

  CHECK(runner.status().urgent_stop);
}

TEST_CASE("A heading command along lethal ground beside the vehicle drives on", "[guidance][lethal][heading]")
{
  auto runner = runner_on_heading(0.5 * 3.14159265, 5.0);
  auto observation = at(47.0, 5.0);
  observation.estimate.state.yaw = 0.5 * 3.14159265;

  (void)runner.update(observation, steps, dt);

  CHECK_FALSE(runner.status().blocked.has_value());
}

namespace {
// Where `odom` lies in `map`: turned to the left by 90 degrees, so that the wall lies across the y axis of `map`.
const control::FrameTransform turned_odom{ .translation = { 3.0, 5.0 }, .rotation = 0.5 * std::numbers::pi };

// The vehicle `x` along the x axis of `odom`.
auto in_turned_odom(double x, double speed) -> control::GuidanceObservation
{
  const auto place = turned_odom.apply({ x, 0.0 });
  control::GuidanceObservation observation{
    .estimate = control::exact_estimate({ .x = place.x(), .y = place.y(), .yaw = turned_odom.rotation, .speed = speed }, 0.0)
  };
  observation.estimate.odom_to_map = turned_odom;
  return observation;
}
}// namespace

TEST_CASE("A route in map stops short of lethal ground on the local map in odom", "[guidance][lethal][odom]")
{
  control::GuidanceRunner runner{ control::GuidanceParams{ .lethal_margin = 1.0 } };
  runner.follow_waypoints({ { 3.0, 5.0 }, { 3.0, 105.0 } },
    control::PathClosure::open,
    control::SpeedProfileParams{ .cruise_speed = 8.0, .max_deceleration = 2.0, .turning_radius = 3.0 });
  runner.set_local_costmap(local_costmap(ground_with_wall));

  (void)runner.update(in_turned_odom(30.0, 8.0), steps, dt);

  REQUIRE(runner.status().blocked.has_value());
  CHECK(runner.status().blocked->distance == Approx(48.5).margin(0.3));
}

TEST_CASE("A heading in map stops short of lethal ground on the local map in odom", "[guidance][lethal][heading][odom]")
{
  auto runner = runner_on_heading(turned_odom.rotation);

  (void)runner.update(in_turned_odom(42.0, 5.0), steps, dt);

  REQUIRE(runner.status().blocked.has_value());
  CHECK(runner.status().blocked->distance == Approx(6.5).margin(0.3));
}
