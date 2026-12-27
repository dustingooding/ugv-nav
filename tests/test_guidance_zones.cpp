#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <optional>
#include <variant>
#include <vector>

#include "control/guidance_runner.hpp"

using Catch::Approx;
using costmap::ZoneKind;

namespace {
constexpr int steps = 60;
constexpr double dt = 0.1;

const costmap::Footprint two_meter_square{ { { -1.0, -1.0 }, { 1.0, -1.0 }, { 1.0, 1.0 }, { -1.0, 1.0 } } };

auto zone(ZoneKind kind, double min_x, double min_y, double max_x, double max_y) -> costmap::Zone
{
  return { "zone", kind, { { min_x, min_y }, { max_x, min_y }, { max_x, max_y }, { min_x, max_y } } };
}

const auto pond = zone(ZoneKind::keep_out, 50.0, -5.0, 60.0, 5.0);

auto profile() -> control::SpeedProfileParams
{
  return { .cruise_speed = 8.0, .max_deceleration = 2.0, .turning_radius = 3.0, .min_turning_radius = 2.5 };
}

auto pivoting_profile() -> control::SpeedProfileParams
{
  auto params = profile();
  params.min_turning_radius = 0.0;
  return params;
}

auto runner_with(std::vector<costmap::Zone> zones) -> control::GuidanceRunner
{
  control::GuidanceRunner runner{ control::GuidanceParams{ .lethal_margin = 1.0 } };
  runner.set_speed_profile(profile());
  runner.set_zones(std::move(zones), two_meter_square);
  return runner;
}

auto runner_east(std::vector<costmap::Zone> zones, double from_x = 0.0) -> control::GuidanceRunner
{
  auto runner = runner_with(std::move(zones));
  runner.follow_waypoints({ { from_x, 0.0 }, { 100.0, 0.0 } }, control::PathClosure::open, profile());
  return runner;
}

auto at(double x, double speed, double y = 0.0, double yaw = 0.0) -> control::GuidanceObservation
{
  return { .estimate = control::exact_estimate({ .x = x, .y = y, .yaw = yaw, .speed = speed }, 0.0) };
}

auto comes_to_rest(const control::ReferenceTrajectory& reference) -> bool
{
  return reference.points.back().speed < 1e-6;
}
}// namespace

TEST_CASE("Guidance stops short of a keep-out zone on its course by the outline and the margin", "[guidance][zones]")
{
  auto runner = runner_east({ pond });
  const auto reference = runner.update(at(30.0, 8.0), steps, dt);
  for (const auto& point : reference.points) { CHECK(point.x <= 48.0 + 0.3); }
  CHECK(comes_to_rest(reference));
  REQUIRE(runner.status().blocked.has_value());
  CHECK(runner.status().blocked->kind == control::ImpasseKind::keep_out);
  CHECK(runner.status().blocked->distance == Approx(49.0).margin(0.3));
}

TEST_CASE("Guidance stops short of the edge of the keep-in zone", "[guidance][zones]")
{
  auto runner = runner_east({ zone(ZoneKind::keep_in, -10.0, -10.0, 50.0, 10.0) });
  (void)runner.update(at(30.0, 8.0), steps, dt);
  REQUIRE(runner.status().blocked.has_value());
  CHECK(runner.status().blocked->kind == control::ImpasseKind::keep_in);
}

TEST_CASE("Guidance holds the vehicle at rest short of a zone, and goes on when the zone is gone", "[guidance][zones]")
{
  auto runner = runner_east({ pond });
  CHECK(runner.update(at(47.9, 0.0), steps, dt).tracking == control::TrackingMode::hold);
  CHECK(runner.status().held_short);

  runner.set_zones({}, two_meter_square);
  const auto reference = runner.update(at(47.9, 0.0), steps, dt);
  CHECK(reference.tracking == control::TrackingMode::position);
  CHECK_FALSE(runner.status().blocked.has_value());
}

TEST_CASE("Guidance stops for a zone that is added on its course", "[guidance][zones]")
{
  auto runner = runner_east({});
  (void)runner.update(at(30.0, 8.0), steps, dt);
  CHECK_FALSE(runner.status().blocked.has_value());
  runner.set_zones({ pond }, two_meter_square);
  CHECK(comes_to_rest(runner.update(at(30.0, 8.0), steps, dt)));
}

TEST_CASE("Guidance finds a zone past the start of a closed course", "[guidance][zones]")
{
  auto runner = runner_with({ zone(ZoneKind::keep_out, 8.0, -10.0, 12.0, 2.0) });
  runner.follow_waypoints(
    { { 0.0, 0.0 }, { 40.0, 0.0 }, { 40.0, 40.0 }, { 0.0, 40.0 } }, control::PathClosure::closed, profile());
  (void)runner.update(at(0.0, 2.0, 20.0, -std::numbers::pi / 2.0), steps, dt);
  REQUIRE(runner.status().blocked.has_value());
  CHECK(runner.status().blocked->distance < 12.0);
}

TEST_CASE("Guidance brakes with an urgent stop when a zone is nearer than the planned braking", "[guidance][zones]")
{
  // From 8 m/s the plan needs 16 m. The outline reaches the zone after 9 m.
  auto runner = runner_east({ pond });
  const auto reference = runner.update(at(40.0, 8.0), steps, dt);
  CHECK(reference.points.front().speed == Approx(8.0));
  CHECK(runner.status().urgent_stop);
}

TEST_CASE("Guidance does not call a planned stop short of a zone urgent", "[guidance][zones]")
{
  auto runner = runner_east({ pond });
  (void)runner.update(at(25.0, 8.0), steps, dt);
  CHECK_FALSE(runner.status().urgent_stop);
}

TEST_CASE("Guidance reports a breach and stops when the vehicle is in a keep-out zone", "[guidance][zones]")
{
  auto runner = runner_east({});
  (void)runner.update(at(55.0, 8.0), steps, dt);
  runner.set_zones({ pond }, two_meter_square);

  const auto stopping = runner.update(at(55.0, 8.0), steps, dt);
  CHECK(runner.status().zone_breach == ZoneKind::keep_out);
  CHECK(comes_to_rest(stopping));
  CHECK(runner.update(at(56.0, 0.0), steps, dt).tracking == control::TrackingMode::hold);
  CHECK_FALSE(runner.status().parked);
}

TEST_CASE("A breach is not latched: it ends when the zone is gone", "[guidance][zones]")
{
  auto runner = runner_east({});
  (void)runner.update(at(55.0, 0.0), steps, dt);
  runner.set_zones({ pond }, two_meter_square);
  (void)runner.update(at(55.0, 0.0), steps, dt);
  runner.set_zones({}, two_meter_square);

  const auto reference = runner.update(at(55.0, 0.0), steps, dt);
  CHECK_FALSE(runner.status().zone_breach.has_value());
  CHECK_FALSE(comes_to_rest(reference));
}

TEST_CASE("A route taken in a zone drives the vehicle out of it", "[guidance][zones]")
{
  auto runner = runner_east({ pond }, 55.0);
  const auto reference = runner.update(at(55.0, 0.0), steps, dt);
  CHECK(runner.status().zone_breach == ZoneKind::keep_out);
  CHECK_FALSE(comes_to_rest(reference));
  CHECK_FALSE(runner.status().blocked.has_value());
}

TEST_CASE("A route taken in a zone stops short of the next zone", "[guidance][zones]")
{
  auto runner = runner_east({ pond, zone(ZoneKind::keep_out, 75.0, -5.0, 80.0, 5.0) }, 55.0);
  (void)runner.update(at(55.0, 0.0), steps, dt);
  REQUIRE(runner.status().blocked.has_value());
  CHECK(runner.status().blocked->distance == Approx(19.0).margin(0.3));
}

TEST_CASE("A route taken in a zone that does not leave it holds the vehicle", "[guidance][zones]")
{
  auto runner = runner_east({ zone(ZoneKind::keep_out, 40.0, -5.0, 200.0, 5.0) }, 55.0);
  CHECK(runner.update(at(55.0, 0.0), steps, dt).tracking == control::TrackingMode::hold);
}

TEST_CASE("A vehicle that left a zone may not come back on the same route", "[guidance][zones]")
{
  auto runner = runner_east({ pond }, 55.0);
  (void)runner.update(at(55.0, 1.0), steps, dt);
  (void)runner.update(at(65.0, 1.0), steps, dt);
  CHECK_FALSE(runner.status().zone_breach.has_value());
  CHECK(comes_to_rest(runner.update(at(60.5, 1.0), steps, dt)));
}

TEST_CASE("A change of the zones stops a vehicle that drives out of a zone", "[guidance][zones]")
{
  auto runner = runner_east({ pond }, 55.0);
  (void)runner.update(at(55.0, 0.0), steps, dt);
  runner.set_zones({ zone(ZoneKind::keep_out, 50.0, -9.0, 60.0, 9.0) }, two_meter_square);
  CHECK(runner.update(at(55.0, 0.0), steps, dt).tracking == control::TrackingMode::hold);
}

TEST_CASE("Setting the same zones again does not stop a vehicle that drives out of a zone", "[guidance][zones]")
{
  auto runner = runner_east({ pond }, 55.0);
  (void)runner.update(at(55.0, 0.0), steps, dt);
  runner.set_zones({ pond }, two_meter_square);
  CHECK_FALSE(comes_to_rest(runner.update(at(55.0, 0.0), steps, dt)));
}

TEST_CASE("A heading command stops short of a keep-out zone on its heading", "[guidance][zones]")
{
  auto runner = runner_with({ pond });
  runner.command_heading_speed({ .heading = 0.0, .speed = 8.0 });
  const auto reference = runner.update(at(30.0, 8.0), steps, dt);
  for (const auto& point : reference.points) {
    CHECK(point.x <= 48.0 + 0.3);
    CHECK(point.yaw == Approx(0.0));
  }
  CHECK(comes_to_rest(reference));
  REQUIRE(runner.status().blocked.has_value());
  CHECK(runner.status().blocked->kind == control::ImpasseKind::keep_out);
}

TEST_CASE("A vehicle that takes longer to reach its brakes slows earlier for a zone", "[guidance][zones]")
{
  const auto speed_at_end = [](double reaction_time) {
    auto runner = runner_with({ pond });
    auto params = runner.params();
    params.brake_reaction_time = reaction_time;
    runner.set_params(params);
    runner.command_heading_speed({ .heading = 0.0, .speed = 8.0 });
    return runner.update(at(25.0, 8.0), 20, dt).points.back().speed;
  };

  CHECK(speed_at_end(1.2) < speed_at_end(0.2) - 0.5);
}

TEST_CASE("A heading command looks for a zone as far ahead as its settings say", "[guidance][zones]")
{
  const auto finds_pond = [](double least_look_ahead, double look_ahead_braking) {
    auto runner = runner_with({ pond });
    auto params = runner.params();
    params.least_look_ahead = least_look_ahead;
    params.look_ahead_braking = look_ahead_braking;
    runner.set_params(params);
    runner.command_heading_speed({ .heading = 0.0, .speed = 4.0 });
    (void)runner.update(at(10.0, 4.0), steps, dt);
    return runner.status().blocked.has_value();
  };

  CHECK_FALSE(finds_pond(10.0, 0.5));
  CHECK(finds_pond(60.0, 0.5));
  CHECK(finds_pond(10.0, 0.1));
}

TEST_CASE("A heading command away from the zone drives on after a stop short of it", "[guidance][zones]")
{
  auto runner = runner_with({ pond });
  runner.command_heading_speed({ .heading = 0.0, .speed = 8.0 });
  CHECK(runner.update(at(47.9, 0.0), steps, dt).tracking == control::TrackingMode::hold);
  CHECK(runner.status().held_short);

  runner.command_heading_speed({ .heading = std::numbers::pi, .speed = 8.0 });
  const auto reference = runner.update(at(40.0, 0.0), steps, dt);
  CHECK_FALSE(comes_to_rest(reference));
  CHECK_FALSE(runner.status().blocked.has_value());
  CHECK_FALSE(runner.status().held_short);
}

TEST_CASE("A heading command far from any zone gives the plain heading reference", "[guidance][zones]")
{
  auto runner = runner_with({ pond });
  runner.command_heading_speed({ .heading = std::numbers::pi / 2.0, .speed = 5.0 });
  const auto reference = runner.update(at(0.0, 5.0, 0.0, std::numbers::pi / 2.0), steps, dt);
  CHECK(reference.points.back().speed == Approx(5.0));
  CHECK_FALSE(runner.status().blocked.has_value());
}

TEST_CASE("A heading command counts the turn onto the heading: a turn into a zone is blocked", "[guidance][zones]")
{
  // The turn from east to north passes through the zone ahead. The ray north from the vehicle does not.
  auto runner = runner_with({ zone(ZoneKind::keep_out, 3.0, 1.5, 6.0, 20.0) });
  runner.command_heading_speed({ .heading = std::numbers::pi / 2.0, .speed = 3.0 });
  (void)runner.update(at(0.0, 3.0), steps, dt);
  CHECK(runner.status().blocked.has_value());
}

TEST_CASE("A heading command given in a zone drives the vehicle out of it at the nudge speed", "[guidance][zones]")
{
  auto runner = runner_with({ pond });
  runner.command_heading_speed({ .heading = 0.0, .speed = 8.0 });
  const auto reference = runner.update(at(55.0, 0.0), steps, dt);
  CHECK(runner.status().zone_breach == ZoneKind::keep_out);
  CHECK(reference.points.back().speed == Approx(control::GuidanceParams{}.nudge_speed));
  CHECK_FALSE(runner.status().blocked.has_value());
}

TEST_CASE("A heading command given outside the keep-in zone drives the vehicle back into it", "[guidance][zones]")
{
  auto runner = runner_with({ zone(ZoneKind::keep_in, -50.0, -50.0, 50.0, 50.0) });
  runner.command_heading_speed({ .heading = std::numbers::pi, .speed = 5.0 });
  const auto reference = runner.update(at(55.0, 0.0, 0.0, std::numbers::pi), steps, dt);
  CHECK(runner.status().zone_breach == ZoneKind::keep_in);
  CHECK(reference.points.back().speed > 0.5);
}

TEST_CASE("A heading command that does not lead out of the zone holds the vehicle", "[guidance][zones]")
{
  auto runner = runner_with({ zone(ZoneKind::keep_in, -50.0, -50.0, 50.0, 50.0) });
  runner.command_heading_speed({ .heading = 0.0, .speed = 5.0 });
  CHECK(runner.update(at(55.0, 0.0), steps, dt).tracking == control::TrackingMode::hold);
  CHECK(runner.status().held_short);
}

TEST_CASE("The heading command that took the vehicle into a zone does not drive it on", "[guidance][zones]")
{
  auto runner = runner_with({});
  runner.command_heading_speed({ .heading = 0.0, .speed = 5.0 });
  (void)runner.update(at(55.0, 1.0), steps, dt);
  runner.set_zones({ pond }, two_meter_square);
  CHECK(comes_to_rest(runner.update(at(55.0, 1.0), steps, dt)));
  CHECK(runner.status().urgent_stop);
}

TEST_CASE("A new heading command in a zone waits until the vehicle has stopped to a crawl", "[guidance][zones]")
{
  auto runner = runner_with({ pond });
  runner.command_heading_speed({ .heading = 0.0, .speed = 8.0 });
  CHECK(comes_to_rest(runner.update(at(52.0, 6.0), steps, dt)));
  CHECK(runner.status().urgent_stop);
  CHECK_FALSE(comes_to_rest(runner.update(at(54.0, 0.3), steps, dt)));
}

TEST_CASE("A nudge out of a zone stops short of the next zone", "[guidance][zones]")
{
  auto runner = runner_with({ pond, zone(ZoneKind::keep_out, 64.0, -5.0, 70.0, 5.0) });
  runner.command_heading_speed({ .heading = 0.0, .speed = 5.0 });
  (void)runner.update(at(59.0, 0.5), steps, dt);
  REQUIRE(runner.status().blocked.has_value());
  CHECK(runner.status().blocked->distance == Approx(4.0).margin(0.3));
}

TEST_CASE("A heading command starts to brake for a zone early enough for the drive to swing to the brakes",
  "[guidance][zones]")
{
  // From 8 m/s at 2 m/s², the braking alone takes 16 m. The stop is 18 m ahead.
  auto runner = runner_with({ pond });
  runner.command_heading_speed({ .heading = 0.0, .speed = 8.0 });
  const auto reference = runner.update(at(30.0, 8.0), steps, dt);
  CHECK(reference.points.front().speed < 8.0);
}

TEST_CASE("A vehicle that turns away from a zone slows until it can stop on the heading that it has",
  "[guidance][zones]")
{
  // On the turn north, the outline passes clear of the zone 20 m ahead.
  auto runner = runner_with({ zone(ZoneKind::keep_out, 30.0, -20.0, 40.0, 20.0) });
  runner.command_heading_speed({ .heading = std::numbers::pi / 2.0, .speed = 10.0 });
  const auto reference = runner.update(at(10.0, 6.0), steps, dt);
  CHECK_FALSE(runner.status().blocked.has_value());
  CHECK(reference.points.back().speed < 9.0);
  CHECK(reference.points.back().speed > 1.0);
}

TEST_CASE("A vehicle close to a zone still turns away from it at a crawl", "[guidance][zones]")
{
  auto runner = runner_with({ zone(ZoneKind::keep_out, 50.0, -20.0, 60.0, 0.5) });
  runner.command_heading_speed({ .heading = std::numbers::pi, .speed = 5.0 });
  const auto reference = runner.update(at(44.5, 0.0), steps, dt);
  CHECK(reference.points.back().speed >= 1.0);
}

TEST_CASE("A heading command turns no tighter than the learned grip allows", "[guidance][zones]")
{
  // At 6 m/s the comfort limit gives a turn of 14 m radius. On 1 m/s² of grip the turn is over 36 m, into the zone.
  auto runner = runner_with({ zone(ZoneKind::keep_out, 25.0, -20.0, 30.0, 60.0) });
  runner.command_heading_speed({ .heading = std::numbers::pi / 2.0, .speed = 6.0 });
  auto observation = at(0.0, 6.0);
  (void)runner.update(observation, steps, dt);
  CHECK_FALSE(runner.status().blocked.has_value());
  observation.ground.grip = 1.0;
  (void)runner.update(observation, steps, dt);
  CHECK(runner.status().blocked.has_value());
}

TEST_CASE("A vehicle that pivots turns in place away from a zone ahead of its nose", "[guidance][zones]")
{
  auto runner = runner_with({ pond });
  runner.set_speed_profile(pivoting_profile());
  runner.command_heading_speed({ .heading = std::numbers::pi, .speed = 2.0 });
  const auto reference = runner.update(at(48.0, 0.0), steps, dt);
  CHECK(reference.tracking == control::TrackingMode::heading_speed);
  CHECK(reference.points.front().yaw == Approx(std::numbers::pi));
  CHECK(reference.points.back().speed < 1.0);
  CHECK_FALSE(runner.status().blocked.has_value());
}

TEST_CASE("A vehicle that pivots holds when the turn in place takes its outline into a zone", "[guidance][zones]")
{
  auto runner = runner_with({ pond });
  runner.set_speed_profile(pivoting_profile());
  runner.command_heading_speed({ .heading = std::numbers::pi, .speed = 2.0 });
  CHECK(runner.update(at(48.8, 0.0), steps, dt).tracking == control::TrackingMode::hold);
  CHECK(runner.status().held_short);
}

TEST_CASE("A vehicle that cannot pivot holds when its turn away sweeps into the zone ahead", "[guidance][zones]")
{
  auto runner = runner_with({ pond });
  runner.command_heading_speed({ .heading = std::numbers::pi, .speed = 2.0 });
  CHECK(runner.update(at(48.0, 0.0), steps, dt).tracking == control::TrackingMode::hold);
  CHECK(runner.status().held_short);
}

TEST_CASE("A vehicle that pivots does not drive toward a zone that it turns away from", "[guidance][zones]")
{
  auto runner = runner_with({ pond });
  runner.set_speed_profile(pivoting_profile());
  runner.command_heading_speed({ .heading = std::numbers::pi, .speed = 2.0 });
  // The outline is 1 m from the zone on the heading that the vehicle has, 30 degrees into the turn.
  const auto reference = runner.update(at(47.7, 0.0, 0.0, std::numbers::pi / 6.0), steps, dt);
  CHECK(reference.points.back().speed < 1.0);
  CHECK_FALSE(runner.status().blocked.has_value());
}

TEST_CASE("A vehicle that pivots stops its approach to a zone while it still has room to turn in place",
  "[guidance][zones]")
{
  auto runner = runner_with({ pond });
  runner.set_speed_profile(pivoting_profile());
  runner.command_heading_speed({ .heading = 0.75 * std::numbers::pi, .speed = 2.0 });
  // Almost along the zone: the zone is far on this heading, and the corners have 0.09 m to spare in a turn in place.
  const auto reference = runner.update(at(48.5, 0.0, 0.0, 0.45 * std::numbers::pi), steps, dt);
  CHECK(reference.points.back().speed == Approx(0.0));
  CHECK_FALSE(runner.status().blocked.has_value());
}

TEST_CASE("A vehicle that pivots drives along a zone that is close to its side", "[guidance][zones]")
{
  auto runner = runner_with({ pond });
  runner.set_speed_profile(pivoting_profile());
  runner.command_heading_speed({ .heading = 0.5 * std::numbers::pi, .speed = 2.0 });
  const auto reference = runner.update(at(48.8, 0.0, 0.0, 0.5 * std::numbers::pi), steps, dt);
  CHECK(reference.points.back().speed == Approx(2.0));
}

namespace {
// The vehicle stands or drives east toward the pond, and its route runs 8 m north of it, past the pond.
auto beside_its_route(const control::SpeedProfileParams& params) -> control::GuidanceRunner
{
  auto runner = runner_with({ pond });
  runner.follow_waypoints({ { 0.0, 8.0 }, { 100.0, 8.0 } }, control::PathClosure::open, params);
  return runner;
}
}// namespace

TEST_CASE("A vehicle off its course holds when a zone at its nose leaves no room to turn back", "[guidance][zones]")
{
  auto runner = beside_its_route(profile());
  const auto reference = runner.update(at(48.0, 0.0), steps, dt);
  CHECK(reference.tracking == control::TrackingMode::hold);
  CHECK(runner.status().held_short);
  REQUIRE(runner.status().blocked.has_value());
  CHECK(runner.status().blocked->kind == control::ImpasseKind::keep_out);
}

TEST_CASE("A vehicle that pivots turns in place toward its course when a zone is at its nose", "[guidance][zones]")
{
  auto runner = beside_its_route(pivoting_profile());
  const auto reference = runner.update(at(48.0, 0.0), steps, dt);
  CHECK(reference.tracking == control::TrackingMode::heading_speed);
  CHECK(reference.points.back().speed < 1.0);
  CHECK(reference.points.back().yaw > 0.5);
  CHECK_FALSE(runner.status().blocked.has_value());
}

TEST_CASE("A vehicle off its course drives back to it when no zone is near ahead", "[guidance][zones]")
{
  auto runner = beside_its_route(profile());
  CHECK(runner.update(at(10.0, 0.0), steps, dt).tracking == control::TrackingMode::position);
  CHECK_FALSE(runner.status().blocked.has_value());
}

TEST_CASE("A fast vehicle off its course brakes hard when a zone ahead is nearer than the planned braking",
  "[guidance][zones]")
{
  auto runner = beside_its_route(profile());
  const auto reference = runner.update(at(42.0, 8.0), steps, dt);
  CHECK(runner.status().urgent_stop);
  CHECK(comes_to_rest(reference));
}

TEST_CASE("A vehicle that must stop short of a zone at once stops on the heading that it has, not on the commanded one",
  "[guidance][zones]")
{
  auto runner = runner_with({ pond });
  runner.command_heading_speed({ .heading = std::numbers::pi / 2.0, .speed = 2.0 });
  const auto reference = runner.update(at(47.8, 0.8), steps, dt);
  for (const auto& point : reference.points) { CHECK(point.yaw == Approx(0.0)); }
  CHECK(comes_to_rest(reference));
}

namespace {
// The profile on known flat ground, where the brakes give 6 m/s² and a comfortable stop takes 2 m/s².
auto profile_with_brakes() -> control::SpeedProfileParams
{
  auto params = profile();
  params.ground = control::GroundCapability{ .limits = { .max_deceleration = 6.0 } };
  return params;
}

auto parked_runner(std::vector<costmap::Zone> zones) -> control::GuidanceRunner
{
  auto runner = runner_with(std::move(zones));
  runner.set_speed_profile(profile_with_brakes());
  runner.set_gear(control::Gear::park);
  return runner;
}

auto parked_runner_east(std::vector<costmap::Zone> zones) -> control::GuidanceRunner
{
  auto runner = parked_runner(std::move(zones));
  runner.follow_waypoints({ { 0.0, 0.0 }, { 100.0, 0.0 } }, control::PathClosure::open, profile_with_brakes());
  return runner;
}
}// namespace

TEST_CASE("Park stops short of a zone that is nearer than a comfortable stop", "[guidance][zones][gear]")
{
  // From 8 m/s a comfortable stop needs 16 m. The outline reaches the zone after 9 m.
  auto runner = parked_runner_east({ pond });

  const auto reference = runner.update(at(40.0, 8.0), steps, dt);

  CHECK(comes_to_rest(reference));
  CHECK(reference.points.back().x < 49.0);
  CHECK(runner.status().urgent_stop);
}

TEST_CASE("Park far from a zone stays a comfortable stop", "[guidance][zones][gear]")
{
  auto runner = parked_runner_east({ pond });

  const auto reference = runner.update(at(20.0, 8.0), steps, dt);

  CHECK(reference.points.back().x == Approx(36.0).margin(0.5));
  CHECK_FALSE(runner.status().urgent_stop);
}

TEST_CASE("Park keeps the margin to a zone that a comfortable stop would only just miss", "[guidance][zones][gear]")
{
  // A comfortable stop ends near x = 48.5: short of the zone (49), but not by the margin of 1 m.
  auto runner = parked_runner_east({ pond });

  const auto reference = runner.update(at(32.3, 8.0), steps, dt);

  CHECK(reference.points.back().x <= 48.0 + 0.3);
  CHECK_FALSE(runner.status().urgent_stop);
}

TEST_CASE("Park does not report a block, which asks the planner for a way around", "[guidance][zones][gear]")
{
  auto runner = parked_runner_east({ pond });

  (void)runner.update(at(40.0, 8.0), steps, dt);

  CHECK_FALSE(runner.status().blocked.has_value());
}

TEST_CASE("Park in a zone brakes as a breach does", "[guidance][zones][gear]")
{
  auto runner = parked_runner_east({});
  (void)runner.update(at(51.0, 8.0), steps, dt);
  runner.set_zones({ pond }, two_meter_square);

  const auto reference = runner.update(at(51.0, 8.0), steps, dt);

  CHECK(reference.points.back().x < 58.0);
  CHECK(runner.status().urgent_stop);
}

TEST_CASE("Park on a heading command stops short of a zone on its heading", "[guidance][zones][gear]")
{
  auto runner = parked_runner({ pond });
  runner.command_heading_speed({ .heading = 0.0, .speed = 8.0 });

  const auto reference = runner.update(at(40.0, 8.0), steps, dt);

  CHECK(comes_to_rest(reference));
  CHECK(reference.points.back().x < 49.0);
  CHECK(runner.status().urgent_stop);
}

TEST_CASE("Park during a turn stops for a zone on the heading that the vehicle has", "[guidance][zones][gear]")
{
  auto runner = parked_runner({ pond });
  runner.command_heading_speed({ .heading = std::numbers::pi / 2.0, .speed = 8.0 });

  const auto reference = runner.update(at(40.0, 8.0), steps, dt);

  CHECK(reference.points.back().x < 49.0);
  for (const auto& point : reference.points) { CHECK(point.yaw == Approx(0.0)); }
  CHECK(runner.status().urgent_stop);
}

TEST_CASE("Park on a heading command far from a zone stays a comfortable stop", "[guidance][zones][gear]")
{
  auto runner = parked_runner({ pond });
  runner.command_heading_speed({ .heading = 0.0, .speed = 8.0 });

  const auto reference = runner.update(at(20.0, 8.0), steps, dt);

  CHECK(reference.points.back().x == Approx(36.0).margin(0.5));
  CHECK_FALSE(runner.status().urgent_stop);
}

TEST_CASE("Park beside the path stops short of a zone ahead of the vehicle", "[guidance][zones][gear]")
{
  auto runner = parked_runner_east({ pond });

  const auto reference = runner.update(at(40.0, 8.0, 3.0), steps, dt);

  CHECK(reference.points.back().x < 49.0);
  CHECK(runner.status().urgent_stop);
}

namespace {
// Why the vehicle stops or holds. Empty while it drives.
auto stop_cause(const control::GuidanceRunner& runner) -> std::optional<control::StopCause>
{
  const auto& motion = runner.status().motion;
  if (const auto* stopping = std::get_if<control::Stopping>(&motion)) { return stopping->stop.cause; }
  if (const auto* hold = std::get_if<control::Holding>(&motion)) { return hold->cause; }
  return std::nullopt;
}
}// namespace

TEST_CASE("The guidance reports the first cause in rank for a vehicle that stops for more than one",
  "[guidance][motion]")
{
  auto runner = runner_east({});
  (void)runner.update(at(55.0, 8.0), steps, dt);
  CHECK_FALSE(stop_cause(runner).has_value());

  runner.set_gear(control::Gear::park);
  (void)runner.update(at(55.0, 8.0), steps, dt);
  CHECK(stop_cause(runner) == control::StopCause::park);

  runner.set_zones({ pond }, two_meter_square);
  (void)runner.update(at(55.0, 8.0), steps, dt);
  CHECK(stop_cause(runner) == control::StopCause::zone_breach);

  runner.emergency_stop();
  (void)runner.update(at(55.0, 8.0), steps, dt);
  CHECK(stop_cause(runner) == control::StopCause::emergency);
}

TEST_CASE("The guidance reports a planned stop before a zone, and a near block when the zone is too near",
  "[guidance][motion]")
{
  auto planned = runner_east({ pond });
  (void)planned.update(at(25.0, 8.0), steps, dt);
  CHECK(stop_cause(planned) == control::StopCause::planned_stop);

  auto near = runner_east({ pond });
  (void)near.update(at(40.0, 8.0), steps, dt);
  CHECK(stop_cause(near) == control::StopCause::near_block);
}

TEST_CASE("A vehicle that moves without a command stops on its own heading in Park", "[guidance][motion][gear]")
{
  auto runner = runner_with({});
  runner.set_gear(control::Gear::park);

  const auto reference = runner.update(at(0.0, 5.0, 0.0, std::numbers::pi / 2.0), steps, dt);

  CHECK(comes_to_rest(reference));
  CHECK(reference.points.back().x == Approx(0.0).margin(1e-6));
  CHECK(reference.points.back().y > 1.0);
}
