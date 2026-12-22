#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <memory>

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
  CHECK(report.route_judged);
  REQUIRE(report.route_impasse.has_value());
  CHECK(report.route_impasse->kind == control::ImpasseKind::lethal_ground);
  CHECK(report.route_impasse->distance == Approx(48.5).margin(0.3));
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
